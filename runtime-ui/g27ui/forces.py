"""ForceManager: every force this tool can produce goes through here.

Safety properties:
* all magnitudes are clamped to ``max_force`` (default 60% of full scale);
* every force has a deadline (watchdog) after which it is stopped/erased;
  evdev effects additionally carry replay.length so the kernel stops them too;
* stop_all() erases every uploaded evdev effect and sends the raw
  "stop all slots" packet when hidraw is writable;
* closing the evdev fd (shutdown/unplug) makes the kernel drop our effects.
"""
from __future__ import annotations

import time

from . import ffpackets as fp
from .devio import errstr

EFFECT_KINDS = {
    "spring": fp.FF_SPRING,
    "damper": fp.FF_DAMPER,
    "friction": fp.FF_FRICTION,
    "sine": fp.FF_PERIODIC,
}

# Raw-packet slots used for each test (constant uses F0 like hid-lg4ff).
RAW_SLOTS = {"constant": fp.SLOT_F0, "spring": fp.SLOT_F1, "damper": fp.SLOT_F2,
             "friction": fp.SLOT_F3, "sine": fp.SLOT_F3, "raw": 0xF}


class ForceError(Exception):
    def __init__(self, message: str, *, hint: str | None = None, status: int = 409):
        super().__init__(message)
        self.hint = hint
        self.status = status


class ForceManager:
    def __init__(self, max_force: float = fp.DEFAULT_MAX_FORCE,
                 constant_timeout: float = 3.0, effect_timeout: float = 5.0,
                 clock=time.monotonic) -> None:
        self.max_force = fp.clamp(max_force, 0.0, 1.0)
        self.constant_timeout = constant_timeout
        self.effect_timeout = effect_timeout
        self.clock = clock
        self.evdev = None
        self.hidraw = None
        self.active: dict[str, dict] = {}
        self.history: list[dict] = []
        self.gain: int | None = None          # percent, last value we set
        self.autocenter: int | None = None    # percent, last value we set

    # ----------------------------------------------------------- devices
    def attach(self, evdev=None, hidraw=None) -> None:
        self.evdev, self.hidraw = evdev, hidraw

    def detach_evdev(self) -> None:
        # kernel erases our effects when the fd is closed
        self.active = {k: v for k, v in self.active.items() if v["backend"] != "evdev"}
        self.evdev = None

    def detach_hidraw(self) -> None:
        self.active = {k: v for k, v in self.active.items() if v["backend"] != "hidraw"}
        self.hidraw = None

    def _evdev_ok(self, code: int | None = None) -> bool:
        ev = self.evdev
        return bool(ev and ev.writable and (code is None or ev.ff_supported(code)))

    def _log(self, action: str, **kw) -> None:
        self.history.append({"t": time.time(), "action": action, **kw})
        del self.history[:-30]

    # ------------------------------------------------------------ forces
    def _limit_duration(self, duration: float | None, default: float) -> float:
        if duration is None:
            duration = default
        return float(fp.clamp(float(duration), 0.1, max(default, 0.1)))

    def constant(self, level: float, duration: float | None = None) -> dict:
        """level: -1..1 (sign = direction). Auto-stops after duration."""
        requested = float(level)
        applied = fp.clamp_fraction(requested, self.max_force)
        duration = self._limit_duration(duration, self.constant_timeout)
        if abs(applied) < 1e-3:
            self.stop("constant")
            return {"ok": True, "stopped": True, "applied": 0.0}
        if self._evdev_ok(fp.FF_CONSTANT):
            prev = self.active.get("constant")
            eid = prev["id"] if prev and prev["backend"] == "evdev" else -1
            effect = fp.constant_effect(applied, int(duration * 1000), self.max_force, eid)
            eid = self.evdev.upload(effect)
            self.evdev.play(eid, 1)
            backend = "evdev"
        elif self.hidraw:
            self.hidraw.send(fp.constant(applied, self.max_force))
            eid = None
            backend = "hidraw"
        else:
            raise ForceError("Sem backend de FFB gravável (evdev sem escrita e hidraw inacessível)",
                             hint="udev")
        self.active["constant"] = {"backend": backend, "id": eid, "level": applied,
                                   "deadline": self.clock() + duration, "started": time.time()}
        self._log("constant", level=applied, requested=requested, backend=backend)
        return {"ok": True, "backend": backend, "applied": applied,
                "requested": requested, "clamped": abs(applied - requested) > 1e-6,
                "duration": duration}

    def effect(self, kind: str, strength: float, duration: float | None = None,
               period_ms: int = 200, deadband: int = 2, hires: bool = True) -> dict:
        if kind not in EFFECT_KINDS:
            raise ForceError(f"tipo de efeito desconhecido: {kind}", status=400)
        requested = float(strength)
        s = fp.clamp_strength(requested, self.max_force)
        duration = self._limit_duration(duration, self.effect_timeout)
        code = EFFECT_KINDS[kind]
        evdev_error = None
        self.stop(kind)
        if self.evdev and self.evdev.writable:
            if not self.evdev.ff_supported(code):
                evdev_error = f"kernel não anuncia {fp.FF_NAMES[code]} para este dispositivo"
            try:
                if kind == "sine":
                    eff = fp.periodic_effect(s, period_ms, int(duration * 1000), self.max_force)
                else:
                    eff = fp.condition_effect(code, s, int(duration * 1000), self.max_force)
                eid = self.evdev.upload(eff)
                self.evdev.play(eid, 1)
                self.active[kind] = {"backend": "evdev", "id": eid, "strength": s,
                                     "deadline": self.clock() + duration, "started": time.time()}
                self._log(kind, strength=s, backend="evdev")
                return {"ok": True, "backend": "evdev", "applied": s, "duration": duration}
            except OSError as exc:
                evdev_error = (evdev_error + "; " if evdev_error else "") + \
                    f"EVIOCSFF rejeitado pelo kernel ({errstr(exc)})"
        elif not self.evdev:
            evdev_error = "evdev não conectado"
        else:
            evdev_error = "evdev sem permissão de escrita"
        if self.hidraw:
            slot = RAW_SLOTS[kind]
            if kind == "spring":
                pkt = fp.spring(s, deadband, slot, hires, self.max_force)
            elif kind == "damper":
                pkt = fp.damper(s, slot, hires, self.max_force)
            elif kind == "friction":
                pkt = fp.friction(s, slot, self.max_force)
            else:
                pkt = fp.triangle(s, slot=slot, max_force=self.max_force)
            self.hidraw.send(pkt)
            self.active[kind] = {"backend": "hidraw", "id": None, "slot": slot, "strength": s,
                                 "deadline": self.clock() + duration, "started": time.time(),
                                 "packet": fp.hexstr(pkt)}
            self._log(kind, strength=s, backend="hidraw", packet=fp.hexstr(pkt))
            return {"ok": True, "backend": "hidraw", "applied": s, "duration": duration,
                    "packet": fp.hexstr(pkt), "evdev": evdev_error}
        raise ForceError(f"{kind}: indisponível. evdev: {evdev_error}. "
                         "hidraw: sem acesso (precisa de regra udev)", hint="udev")

    def raw(self, pkt: bytes, allow_unsafe: bool = False, duration: float | None = None) -> dict:
        if not self.hidraw:
            raise ForceError("hidraw inacessível: pacotes crus precisam de regra udev", hint="udev")
        info = fp.inspect_raw(pkt, self.max_force)
        if info["blocked"] and not allow_unsafe:
            raise ForceError(f"bloqueado por segurança: {info['blocked']}", status=400)
        out = info["packet"]
        self.hidraw.send(out)
        if info["is_force"]:
            duration = self._limit_duration(duration, self.effect_timeout)
            self.active["raw"] = {"backend": "hidraw", "id": None, "slot": 0xF,
                                  "deadline": self.clock() + duration, "started": time.time(),
                                  "packet": fp.hexstr(out)}
        self._log("raw", packet=fp.hexstr(out), desc=fp.describe(out))
        return {"ok": True, "sent": fp.hexstr(out), "clamped": info["clamped"],
                "description": fp.describe(out), "watchdog": info["is_force"]}

    def send_packets(self, pkts: list[bytes]) -> None:
        if not self.hidraw:
            raise ForceError("hidraw inacessível", hint="udev")
        for p in pkts:
            self.hidraw.send(p)

    # -------------------------------------------------------------- stop
    def stop(self, name: str) -> None:
        entry = self.active.pop(name, None)
        if not entry:
            return
        if entry["backend"] == "evdev" and self.evdev and entry["id"] is not None:
            try:
                self.evdev.stop(entry["id"])
            finally:
                try:
                    self.evdev.erase(entry["id"])
                except OSError:
                    pass
        elif entry["backend"] == "hidraw" and self.hidraw:
            self.hidraw.send(fp.stop_slots(entry.get("slot", 0xF) or 0xF))

    def stop_all(self, reason: str = "user") -> dict:
        errors = []
        for name in list(self.active):
            try:
                self.stop(name)
            except OSError as exc:
                errors.append(f"{name}: {errstr(exc)}")
        self.active.clear()
        if self.hidraw:
            try:
                self.hidraw.send(fp.stop_all())
            except OSError as exc:
                errors.append(f"hidraw: {errstr(exc)}")
        self._log("stop_all", reason=reason)
        return {"ok": not errors, "errors": errors, "raw_stop_sent": bool(self.hidraw)}

    def tick(self) -> list[str]:
        """Watchdog: stop every force past its deadline. Returns stopped names."""
        now = self.clock()
        expired = [k for k, v in self.active.items() if v["deadline"] <= now]
        for name in expired:
            try:
                self.stop(name)
            except OSError:
                self.active.pop(name, None)
            self._log("watchdog_stop", name=name)
        return expired

    # ----------------------------------------------------- gain/autocenter
    def set_gain(self, pct: float) -> dict:
        pct = int(fp.clamp(float(pct), 0, 100))
        if self._evdev_ok(fp.FF_GAIN):
            self.evdev.set_gain(int(pct * 0xFFFF / 100))
            self.gain = pct
            return {"ok": True, "backend": "evdev", "gain": pct}
        raise ForceError("FF_GAIN indisponível (evdev sem escrita)", hint="udev")

    def set_autocenter(self, pct: float) -> dict:
        requested = float(pct)
        pct = int(round(fp.clamp(requested, 0, 100 * self.max_force)))
        mag = int(pct * 0xFFFF / 100)
        if self._evdev_ok(fp.FF_AUTOCENTER):
            self.evdev.set_autocenter(mag)
            backend = "evdev"
        elif self.hidraw:
            self.send_packets(fp.autocenter(mag))
            backend = "hidraw"
        else:
            raise ForceError("FF_AUTOCENTER indisponível", hint="udev")
        self.autocenter = pct
        return {"ok": True, "backend": backend, "autocenter": pct,
                "clamped": pct != int(round(requested))}

    def status(self) -> dict:
        now = self.clock()
        return {
            "max_force_pct": round(self.max_force * 100),
            "constant_timeout_s": self.constant_timeout,
            "effect_timeout_s": self.effect_timeout,
            "active": {k: {kk: vv for kk, vv in v.items() if kk != "deadline"}
                       | {"remaining_s": round(max(0.0, v["deadline"] - now), 2)}
                       for k, v in self.active.items()},
            "gain_pct": self.gain,
            "autocenter_pct": self.autocenter,
            "history": self.history[-10:],
        }
