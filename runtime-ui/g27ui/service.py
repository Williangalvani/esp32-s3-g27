"""WheelService: owns discovery, device handles, UART reader, config actions
and builds the live state snapshot streamed to the UI."""
from __future__ import annotations

import asyncio
import glob
import json
import logging
import os
import stat
import termios
import time

from . import discovery, esp_reset, ffpackets as fp, udev
from .devio import ABS_BY_NAME, ABS_HAT0X, ABS_HAT0Y, EvdevDevice, HidrawDevice, errstr, read_attr, write_attr
from .forces import ForceError, ForceManager
from .logparse import Telemetry
from .uart import LineSplitter, open_readonly

log = logging.getLogger("g27ui")

# HID button n (1-based, firmware report order) -> evdev key code
BUTTONS = [
    (0x120, "B1", "Shifter preto baixo"),
    (0x121, "B2", "Shifter preto esquerda"),
    (0x122, "B3", "Shifter preto direita"),
    (0x123, "B4", "Shifter preto cima"),
    (0x124, "B5", "Paddle direito"),
    (0x125, "B6", "Paddle esquerdo"),
    (0x126, "B7", "Volante dir. topo"),
    (0x127, "B8", "Volante esq. topo"),
    (0x128, "B9", "Vermelho 2"),
    (0x129, "B10", "Vermelho 3"),
    (0x12A, "B11", "Vermelho 4"),
    (0x12B, "B12", "Vermelho 1"),
    (0x12C, "B13", "Marcha 1"),
    (0x12D, "B14", "Marcha 2"),
    (0x12E, "B15", "Marcha 3"),
    (0x12F, "B16", "Marcha 4"),
    (0x2C0, "B17", "Marcha 5"),
    (0x2C1, "B18", "Marcha 6"),
    (0x2C2, "B19", "Volante dir. centro"),
    (0x2C3, "B20", "Volante dir. baixo"),
    (0x2C4, "B21", "Volante esq. centro"),
    (0x2C5, "B22", "Volante esq. baixo"),
    (0x2C6, "B23", "Marcha R (ré)"),
]
# 0x2C6 (B23, Byte 10 bit 0) is Reverse: the firmware sets it in the 6/R slot when the lever is pushed down.
GEAR_KEYS = {0x12C: "1", 0x12D: "2", 0x12E: "3", 0x12F: "4", 0x2C0: "5", 0x2C1: "6", 0x2C6: "R"}
SHIFTER_DOWN_KEY = 0x2C6

DEFAULT_CONFIG = {
    # From the firmware HID report descriptor: bytes throttle, brake, clutch are
    # declared with usages Z, Rz, Y (in that order) -> ABS_Z, ABS_RZ, ABS_Y.
    "axes": {"steering": "ABS_X", "throttle": "ABS_Z", "brake": "ABS_RZ", "clutch": "ABS_Y"},
    # Pedals report 255 when released.
    "invert": {"steering": False, "throttle": True, "brake": True, "clutch": True},
    "max_force_pct": 60,
    "constant_timeout_s": 3.0,
    "effect_timeout_s": 5.0,
}

RANGE_PRESETS = [200, 360, 540, 720, 900]
# After an explicit ESP32 reset: give up waiting for the G27 to re-enumerate after this.
RESET_RECONNECT_TIMEOUT_S = 30.0


class ActionError(Exception):
    def __init__(self, message: str, status: int = 409, hint: str | None = None):
        super().__init__(message)
        self.status = status
        self.hint = hint


def _is_chardev(path: str) -> bool:
    try:
        return stat.S_ISCHR(os.stat(path).st_mode)
    except OSError:
        return False


def load_config(path: str) -> dict:
    cfg = json.loads(json.dumps(DEFAULT_CONFIG))
    try:
        with open(path) as fh:
            user = json.load(fh)
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    except (OSError, ValueError):
        pass
    env = os.environ.get("G27_MAX_FORCE_PCT")
    if env:
        cfg["max_force_pct"] = float(env)
    cfg["max_force_pct"] = fp.clamp(float(cfg["max_force_pct"]), 0, 100)
    return cfg


class WheelService:
    def __init__(self, config_path: str, sys_root: str = "/sys", dev_root: str = "/dev",
                 uart_override: str | None = None, uart_enabled: bool = True) -> None:
        self.config_path = config_path
        self.config = load_config(config_path)
        self.sys_root, self.dev_root = sys_root, dev_root
        self.uart_override = uart_override
        self.uart_enabled = uart_enabled
        self.snapshot: dict = {"connected": False, "paths": {}, "permissions": {}}
        self.ident = None
        self.evdev: EvdevDevice | None = None
        self.hidraw: HidrawDevice | None = None
        self.errors: dict[str, str] = {}
        self.forces = ForceManager(self.config["max_force_pct"] / 100.0,
                                   float(self.config["constant_timeout_s"]),
                                   float(self.config["effect_timeout_s"]))
        self.telemetry = Telemetry()
        self.uart_fd: int | None = None
        self.uart_path: str | None = None
        self.uart_splitter = LineSplitter()
        self.uart_bytes = 0
        self.uart_opened_at: float | None = None
        self.uart_next_try = 0.0
        self.uart_status = "not_found"
        self.uart_other_users: list = []
        self.sysfs: dict = {}
        self.led_sweep_task: asyncio.Task | None = None
        self.loop: asyncio.AbstractEventLoop | None = None
        self.started = time.time()
        self.reset_info: dict | None = None
        self._reset_lock = asyncio.Lock()

    # ================================================================ lifecycle
    async def start(self) -> None:
        self.loop = asyncio.get_running_loop()
        self.rescan()
        self._tasks = [asyncio.create_task(self._discovery_loop()),
                       asyncio.create_task(self._watchdog_loop())]

    async def stop(self) -> None:
        for t in getattr(self, "_tasks", []):
            t.cancel()
        if self.led_sweep_task:
            self.led_sweep_task.cancel()
        try:
            self.forces.stop_all("shutdown")
        except Exception:  # pragma: no cover
            log.exception("stop_all on shutdown")
        self._close_evdev()
        self._close_hidraw()
        self._close_uart("shutdown")

    async def _discovery_loop(self) -> None:
        while True:
            # Rescan faster while waiting for the G27 to come back after a reset.
            await asyncio.sleep(0.5 if self._reset_waiting() else 1.5)
            try:
                self.rescan()
            except Exception:
                log.exception("rescan failed")

    async def _watchdog_loop(self) -> None:
        while True:
            await asyncio.sleep(0.1)
            try:
                stopped = self.forces.tick()
                if stopped:
                    log.info("watchdog stopped: %s", stopped)
            except Exception:
                log.exception("watchdog")

    # ================================================================ discovery
    def rescan(self) -> None:
        snap = discovery.discover(self.sys_root, self.dev_root, self.uart_override)
        ident = discovery.identity(snap)
        if ident != self.ident:
            log.info("device set changed: %s", ident)
            self.ident = ident
            self._close_evdev()
            self._close_hidraw()
        self.snapshot = snap
        p = snap["paths"]
        perms = snap["permissions"]
        if p.get("event") and not self.evdev and (perms.get("event") or {}).get("readable"):
            if not _is_chardev(p["event"]):
                self.errors["event"] = f"{p['event']} não é um dispositivo de caractere"
            else:
                dev = None
                try:
                    dev = EvdevDevice(p["event"])
                    self.loop.add_reader(dev.fd, self._on_evdev)
                    self.evdev = dev
                    self.errors.pop("event", None)
                except OSError as exc:
                    if dev:
                        dev.close()
                    self.errors["event"] = errstr(exc)
        if p.get("hidraw") and not self.hidraw and (perms.get("hidraw") or {}).get("writable") \
                and _is_chardev(p["hidraw"]):
            try:
                self.hidraw = HidrawDevice(p["hidraw"])
                self.errors.pop("hidraw", None)
            except OSError as exc:
                self.hidraw = None
                self.errors["hidraw"] = errstr(exc)
        self.forces.attach(self.evdev, self.hidraw)
        self._read_sysfs()
        if self.uart_enabled:
            self._manage_uart()
        self._track_reset(snap, ident)

    def _read_sysfs(self) -> None:
        hid = self.snapshot.get("hid")
        if not hid:
            self.sysfs = {}
            return
        base = hid["sysfs"]
        out = {}
        for name, info in hid["attrs"].items():
            out[name] = {"value": info["value"], "writable": info["writable"]}
        leds = hid["leds"]
        mask = 0
        for i, led in enumerate(sorted(leds, key=lambda l: l["name"])):
            try:
                if int(led["brightness"] or 0):
                    mask |= 1 << i
            except ValueError:
                pass
        out["leds"] = {"count": len(leds), "mask": mask,
                       "writable": bool(leds) and all(l["writable"] for l in leds),
                       "paths": [os.path.join(base, "leds", l["name"], "brightness") for l in leds]}
        self.sysfs = out

    # ================================================================ evdev
    def _on_evdev(self) -> None:
        try:
            self.evdev.read_events()
        except OSError as exc:
            log.warning("evdev read error (%s) - unplugged?", errstr(exc))
            self.errors["event"] = errstr(exc)
            self._close_evdev()

    def _close_evdev(self) -> None:
        if self.evdev:
            try:
                self.loop.remove_reader(self.evdev.fd)
            except Exception:
                pass
            self.evdev.close()
            self.evdev = None
        self.forces.detach_evdev()

    def _close_hidraw(self) -> None:
        if self.hidraw:
            self.hidraw.close()
            self.hidraw = None
        self.forces.detach_hidraw()

    # ================================================================ UART
    def _tty_users(self, path: str) -> list:
        """Other processes (visible to us) that have the tty open."""
        users = []
        me = os.getpid()
        for fd_dir in glob.glob("/proc/[0-9]*/fd"):
            pid = int(fd_dir.split("/")[2])
            if pid == me:
                continue
            try:
                for fd in os.listdir(fd_dir):
                    try:
                        if os.readlink(os.path.join(fd_dir, fd)) == path:
                            comm = read_attr(f"/proc/{pid}/comm") or "?"
                            users.append({"pid": pid, "comm": comm})
                            break
                    except OSError:
                        continue
            except OSError:
                continue
        return users

    def _manage_uart(self) -> None:
        path = self.snapshot["paths"].get("uart")
        if self.uart_fd is not None and path != self.uart_path:
            self._close_uart("path changed")
        if not path:
            self.uart_status = "not_found"
            return
        # Yield the port to any other program (e.g. a flasher/monitor) so we
        # never steal its bytes. Closing never drops DTR/RTS (HUPCL cleared).
        self.uart_other_users = self._tty_users(path)
        if self.uart_other_users:
            if self.uart_fd is not None:
                self._close_uart("port used by another process")
            self.uart_status = "yielded"
            return
        if self.uart_fd is None and time.monotonic() >= self.uart_next_try:
            perm = self.snapshot["permissions"].get("uart") or {}
            if not perm.get("readable"):
                self.uart_status = "no_permission"
                return
            try:
                self.uart_fd = open_readonly(path)
                self.uart_path = path
                self.uart_opened_at = time.time()
                self.uart_splitter = LineSplitter()
                self.loop.add_reader(self.uart_fd, self._on_uart)
                self.uart_status = "open"
                self.errors.pop("uart", None)
                log.info("UART %s opened read-only", path)
            except OSError as exc:
                self.uart_fd = None
                self.uart_status = "error"
                self.errors["uart"] = errstr(exc)
                self.uart_next_try = time.monotonic() + 5

    def _on_uart(self) -> None:
        try:
            data = os.read(self.uart_fd, 4096)
        except BlockingIOError:
            return
        except OSError as exc:
            self.errors["uart"] = errstr(exc)
            self._close_uart("read error")
            return
        if not data:
            return
        self.uart_bytes += len(data)
        for line in self.uart_splitter.feed(data):
            self.telemetry.feed(line)

    def _close_uart(self, reason: str) -> None:
        if self.uart_fd is not None:
            try:
                self.loop.remove_reader(self.uart_fd)
            except Exception:
                pass
            try:
                os.close(self.uart_fd)
            except OSError:
                pass
            log.info("UART closed (%s)", reason)
            self.uart_fd = None
            self.uart_next_try = time.monotonic() + 3
            self.uart_status = "closed"

    # ================================================================ ESP32 reset
    def _reset_waiting(self) -> bool:
        return bool(self.reset_info and self.reset_info["phase"] == "waiting")

    def _track_reset(self, snap: dict, ident) -> None:
        """Follow the G27 re-enumeration after an explicit reset (pure bookkeeping:
        evdev/hidraw are reopened by the normal rescan logic above)."""
        r = self.reset_info
        if not r or r["phase"] != "waiting":
            return
        now = time.time()
        if not snap.get("connected"):
            r["saw_disconnect"] = True
        elif r["saw_disconnect"] or ident != r["prev_ident"]:
            r["phase"] = "reconnected"
            r["reconnected_after_s"] = round(now - r["at"], 1)
            log.info("G27 re-enumerated %.1fs after ESP32 reset", now - r["at"])
            return
        if now - r["at"] > RESET_RECONNECT_TIMEOUT_S:
            r["phase"] = "timeout"
            log.warning("G27 did not re-enumerate within %.0fs after ESP32 reset",
                        RESET_RECONNECT_TIMEOUT_S)

    def reset_status(self) -> dict | None:
        r = self.reset_info
        if not r:
            return None
        out = {k: v for k, v in r.items() if k != "prev_ident"}
        out["elapsed_s"] = round(time.time() - r["at"], 1)
        out["evdev_open"] = bool(self.evdev)
        return out

    async def reset_esp32(self) -> dict:
        """Hardware-reset the ESP32-S3 by pulsing RTS on its USB-UART bridge.

        The only code path that changes modem lines; reached only from
        POST /api/reset-esp32. Never targets the native USB-JTAG port.
        """
        if self._reset_lock.locked():
            raise ActionError("reset do ESP32 já em andamento", status=409)
        async with self._reset_lock:
            if not self.uart_enabled:
                raise ActionError("UART desabilitada (--no-uart): o reset usa a linha RTS da UART",
                                  status=409)
            reader_open = self.uart_fd is not None
            path = self.uart_path if reader_open else self.snapshot["paths"].get("uart")
            by_id = (self.snapshot.get("uart") or {}).get("by_id")
            if not path or not os.path.exists(path):
                raise ActionError("nenhuma porta UART (ponte CH343 1a86:55d3) conectada", status=404)
            if discovery.is_esp_jtag(path, by_id, self.sys_root, self.dev_root):
                raise ActionError(f"{by_id or path} é a porta USB-JTAG nativa do ESP32: "
                                  "reset recusado (use a porta da ponte UART)", status=409)
            users = self._tty_users(path)
            if users:
                who = ", ".join(f"{u['comm']}#{u['pid']}" for u in users)
                raise ActionError(f"porta {path} em uso por {who}: reset recusado", status=409)

            # The board is about to reboot: stop every force first.
            if self.led_sweep_task and not self.led_sweep_task.done():
                self.led_sweep_task.cancel()
            self.forces.stop_all("esp32_reset")

            # Pulse on our own fd: a dup() of the reader's fd (same O_RDONLY open,
            # unaffected if the reader closes its fd meanwhile) or, if the reader
            # is not open, a temporary read-only open configured like the reader's.
            try:
                fd = os.dup(self.uart_fd) if reader_open else open_readonly(path)
            except PermissionError as exc:
                raise ActionError(f"UART {path}: {errstr(exc)}", status=403)
            except termios.error as exc:
                raise ActionError(f"UART {path}: termios: {exc}", status=500)
            prev_ident = self.ident
            self.reset_info = {"phase": "resetting", "at": time.time(), "port": path,
                               "by_id": by_id, "saw_disconnect": False, "prev_ident": prev_ident}
            try:
                res = await esp_reset.pulse_reset(
                    fd, reopen_rw=lambda: os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK))
            except BaseException as exc:
                self.reset_info.update(phase="error", error=str(exc))
                raise
            finally:
                os.close(fd)
            self.reset_info.update(phase="waiting", at=time.time())
            log.warning("ESP32 reset via RTS on %s (%s, %d ms)", by_id or path, res["method"],
                        res["hold_ms"])
            return {"ok": True, "port": path, "by_id": by_id,
                    "fd": "dup(reader fd)" if reader_open else "temporary read-only open",
                    **res, "waiting_reconnect": True,
                    "reconnect_timeout_s": RESET_RECONNECT_TIMEOUT_S}

    # ================================================================ live state
    def _axis(self, role: str) -> dict:
        ev = self.evdev
        name = self.config["axes"].get(role)
        code = ABS_BY_NAME.get(name)
        if not ev or code is None or code not in ev.abs:
            return {"axis": name, "raw": None, "value": None}
        raw = ev.abs[code]
        info = ev.absinfo.get(code) or {"min": 0, "max": 255}
        lo, hi = info["min"], info["max"]
        span = (hi - lo) or 1
        norm = (raw - lo) / span
        if self.config["invert"].get(role):
            norm = 1.0 - norm
        return {"axis": name, "raw": raw, "min": lo, "max": hi, "value": round(norm, 4)}

    def current_range(self) -> int:
        try:
            return int((self.sysfs.get("range") or {}).get("value"))
        except (TypeError, ValueError):
            wr = self.telemetry.wheel_range
            return wr["degrees"] if wr else 900

    def live(self) -> dict:
        ev = self.evdev
        steer = self._axis("steering")
        rng = self.current_range()
        if steer["raw"] is not None:
            centered = steer["value"] * 2 - 1
            steer["centered"] = round(centered, 4)
            steer["angle_deg"] = round(centered * rng / 2, 1)
        keys = ev.keys if ev else {}
        buttons = {label: keys.get(code, 0) for code, label, _ in BUTTONS}
        gear = None
        if ev:
            gear = next((g for code, g in GEAR_KEYS.items() if keys.get(code)), "N")
            sh = self.telemetry.shifter
            if gear == "N" and sh and sh.get("gear") == "R" and time.time() - sh["t"] < 3:
                gear = "R"
        return {
            "t": time.time(),
            "connected": bool(ev),
            "range": rng,
            "steering": steer,
            "pedals": {r: self._axis(r) for r in ("throttle", "brake", "clutch")},
            "hat": {"x": ev.abs.get(ABS_HAT0X, 0), "y": ev.abs.get(ABS_HAT0Y, 0)} if ev else None,
            "buttons": buttons,
            "shifter_down": keys.get(SHIFTER_DOWN_KEY, 0),
            "gear": gear,
            "events": ev.events if ev else 0,
        }

    def uart_info(self) -> dict:
        t = self.telemetry
        return {"status": self.uart_status, "path": self.uart_path or self.snapshot["paths"].get("uart"),
                "by_id": (self.snapshot.get("uart") or {}).get("by_id"),
                "bytes": self.uart_bytes, "opened_at": self.uart_opened_at,
                "other_users": self.uart_other_users,
                "last_line_age_s": round(time.time() - t.last_line_time, 1) if t.last_line_time else None,
                "enabled": self.uart_enabled}

    def capabilities(self) -> dict:
        ev = self.evdev
        ev_w = bool(ev and ev.writable)
        hid_w = bool(self.hidraw)
        s = self.sysfs

        def cap(ok: bool, via: str | None, reason: str | None = None, hint: str | None = None):
            return {"available": ok, "via": via if ok else None, "reason": None if ok else reason,
                    "hint": None if ok else hint}

        rng_sys = bool((s.get("range") or {}).get("writable"))
        leds_sys = bool((s.get("leds") or {}).get("writable"))
        comb_sys = bool((s.get("combine_pedals") or {}).get("writable"))
        no_dev = not self.snapshot.get("connected")
        dis = "G27 não conectado"
        return {
            "range": cap(rng_sys or hid_w, "sysfs" if rng_sys else "hidraw",
                         dis if no_dev else "sysfs 'range' sem permissão de escrita (EACCES) e hidraw inacessível",
                         "udev"),
            "combine_pedals": cap(comb_sys, "sysfs",
                                  dis if no_dev else "sysfs 'combine_pedals' sem permissão de escrita (EACCES)",
                                  "udev"),
            "leds": cap(leds_sys or hid_w, "sysfs" if leds_sys else "hidraw",
                        dis if no_dev else "leds/*/brightness sem permissão de escrita e hidraw inacessível",
                        "udev"),
            "autocenter": cap((ev_w and ev.ff_supported(fp.FF_AUTOCENTER)) or hid_w,
                              "evdev" if ev_w else "hidraw",
                              dis if no_dev else "evdev sem escrita", "udev"),
            "gain": cap(ev_w and ev.ff_supported(fp.FF_GAIN), "evdev",
                        dis if no_dev else "evdev sem escrita / FF_GAIN ausente", "udev"),
            "constant": cap((ev_w and ev.ff_supported(fp.FF_CONSTANT)) or hid_w,
                            "evdev" if ev_w else "hidraw", dis if no_dev else "sem backend FFB", "udev"),
            **{k: cap(hid_w or bool(ev_w and ev.ff_supported(code)),
                      "evdev" if (ev_w and ev.ff_supported(code)) else "hidraw",
                      dis if no_dev else f"kernel não anuncia {fp.FF_NAMES[code]} (hid-lg4ff só expõe "
                      "FF_CONSTANT) e /dev/hidraw está inacessível", "udev")
               for k, code in (("spring", fp.FF_SPRING), ("damper", fp.FF_DAMPER),
                               ("friction", fp.FF_FRICTION), ("sine", fp.FF_PERIODIC))},
            "raw": cap(hid_w, "hidraw", dis if no_dev else "/dev/hidraw sem permissão (crw------- root)", "udev"),
        }

    def devices(self) -> dict:
        snap = self.snapshot
        return {
            "connected": snap.get("connected"),
            "paths": snap.get("paths"),
            "by_id": snap.get("by_id"),
            "permissions": snap.get("permissions"),
            "usb": (snap.get("hid") or {}).get("usb"),
            "hid": {k: v for k, v in (snap.get("hid") or {}).items() if k not in ("usb",)} or None,
            "uart": self.uart_info(),
            "esp_jtag_ports": snap.get("esp_jtag_ports"),
            "evdev": self.evdev.info() if self.evdev else None,
            "hidraw_open": bool(self.hidraw),
            "errors": self.errors,
            "udev_rules": udev.all_rules(),
        }

    def status(self) -> dict:
        return {
            "server": {"started": self.started, "pid": os.getpid()},
            "live": self.live(),
            "sysfs": self.sysfs,
            "telemetry": self.telemetry.snapshot(),
            "uart": self.uart_info(),
            "esp_reset": self.reset_status(),
            "ffb": self.forces.status(),
            "capabilities": self.capabilities(),
            "config": self.config,
            "devices": self.devices(),
            "buttons_meta": [{"code": hex(c), "id": l, "label": d} for c, l, d in BUTTONS],
            "range_presets": RANGE_PRESETS,
        }

    # ================================================================ actions
    def _require(self, cap: str) -> dict:
        c = self.capabilities()[cap]
        if not c["available"]:
            raise ActionError(c["reason"], hint=c["hint"])
        return c

    def _sysfs_path(self, name: str) -> str:
        return os.path.join(self.snapshot["hid"]["sysfs"], name)

    def _write_sysfs(self, name: str, value) -> None:
        try:
            write_attr(self._sysfs_path(name), value)
        except PermissionError as exc:
            raise ActionError(f"sysfs {name}: {errstr(exc)}", hint="udev")
        except OSError as exc:
            raise ActionError(f"sysfs {name}: {errstr(exc)}", status=500)

    def _refresh(self) -> None:
        self.snapshot = discovery.discover(self.sys_root, self.dev_root, self.uart_override)
        self._read_sysfs()

    def set_range(self, degrees: int) -> dict:
        c = self._require("range")
        degrees = int(fp.clamp(int(degrees), 40, 900))
        if c["via"] == "sysfs":
            self._write_sysfs("range", degrees)
        else:
            self.forces.send_packets([fp.set_range(degrees)])
        self._refresh()
        return {"ok": True, "via": c["via"], "range": degrees,
                "sysfs_value": (self.sysfs.get("range") or {}).get("value")}

    def set_combine_pedals(self, enabled: bool) -> dict:
        self._require("combine_pedals")
        self._write_sysfs("combine_pedals", 1 if enabled else 0)
        self._refresh()
        return {"ok": True, "combine_pedals": (self.sysfs.get("combine_pedals") or {}).get("value")}

    def set_leds(self, mask: int) -> dict:
        c = self._require("leds")
        mask = int(mask) & 0x1F
        if c["via"] == "sysfs":
            for i, path in enumerate(self.sysfs["leds"]["paths"]):
                try:
                    write_attr(path, 1 if mask & (1 << i) else 0)
                except PermissionError as exc:
                    raise ActionError(f"LED {i + 1}: {errstr(exc)}", hint="udev")
        else:
            self.forces.send_packets([fp.set_leds(mask)])
        self._refresh()
        return {"ok": True, "via": c["via"], "mask": mask}

    def led_sweep(self, step_s: float = 0.12, cycles: int = 2) -> dict:
        self._require("leds")
        if self.led_sweep_task and not self.led_sweep_task.done():
            return {"ok": True, "running": True}
        restore = (self.sysfs.get("leds") or {}).get("mask", 0)
        seq = [0, 1, 3, 7, 15, 31, 15, 7, 3, 1] * int(fp.clamp(cycles, 1, 10)) + [0]

        async def run():
            try:
                for m in seq:
                    self.set_leds(m)
                    await asyncio.sleep(fp.clamp(step_s, 0.03, 1.0))
            except ActionError as exc:
                log.warning("led sweep: %s", exc)
            finally:
                try:
                    self.set_leds(restore)
                except ActionError:
                    pass
        self.led_sweep_task = asyncio.create_task(run())
        return {"ok": True, "running": True, "steps": len(seq)}

    def set_mapping(self, axes: dict | None, invert: dict | None) -> dict:
        valid = set(ABS_BY_NAME)
        if axes:
            for role, name in axes.items():
                if role not in DEFAULT_CONFIG["axes"] or name not in valid:
                    raise ActionError(f"mapeamento inválido {role}={name}", status=400)
                self.config["axes"][role] = name
        if invert:
            for role, v in invert.items():
                if role not in DEFAULT_CONFIG["invert"]:
                    raise ActionError(f"papel inválido {role}", status=400)
                self.config["invert"][role] = bool(v)
        self.save_config()
        return {"ok": True, "axes": self.config["axes"], "invert": self.config["invert"]}

    def save_config(self) -> None:
        tmp = self.config_path + ".tmp"
        with open(tmp, "w") as fh:
            json.dump({"axes": self.config["axes"], "invert": self.config["invert"],
                       "max_force_pct": self.config["max_force_pct"],
                       "constant_timeout_s": self.config["constant_timeout_s"],
                       "effect_timeout_s": self.config["effect_timeout_s"]}, fh, indent=2)
        os.replace(tmp, self.config_path)


__all__ = ["WheelService", "ActionError", "ForceError", "BUTTONS", "DEFAULT_CONFIG"]
