"""Tolerant parser for the G27-ESP32S3 firmware UART log (ESP-IDF format).

Line format: ``I (29611) TAG: message``. Two FreeRTOS tasks may print at the
same time, so lines can be interleaved/garbled. The parser therefore uses
strict per-message regexes and never raises: anything it can't fully
understand is returned as a ``raw`` event (still kept in the log ring buffer).
"""
from __future__ import annotations

import re
import time
from collections import deque

HEADER_RE = re.compile(r"([IWEDV]) \((\d+)\) ([A-Za-z0-9_\-.]+): ")

SHIFTER_RE = re.compile(
    r"Shifter: X=(-?\d+), Y=(-?\d+), Down=([01]) \| Neutral=([01]) \| "
    r"Gears: 1=([01]), 2=([01]), 3=([01]), 4=([01]), 5=([01]), 6=([01]), "
    r"R=([01]), Buttons: (\d+)\s*$")
BTN_RE = re.compile(r"Button controller \(PL:(\d+)\) state: 0x([0-9a-fA-F]{1,4})\s*$")
RANGE_RE = re.compile(r"Wheel range set to (\d+) degrees \(normalized: (-?[\d.]+)\)\s*$")
HOMING_DONE_RE = re.compile(
    r"Homing complete: left=(-?\d+), right=(-?\d+), center=(-?\d+), range=(-?\d+)\s*$")
LEFT_LIMIT_RE = re.compile(r"Left limit found at position: (-?\d+)\s*$")
RIGHT_LIMIT_RE = re.compile(r"Right limit found at position: (-?\d+)\s*$")
MOVE_CENTER_RE = re.compile(r"Moving to center position: (-?\d+)\s*$")
REACHED_CENTER_RE = re.compile(r"Reached center position: (-?\d+)\s*$")
FORCE_EVAL_RE = re.compile(r"Force (\d): (\w+) force\s*$")
TOTAL_FORCES_RE = re.compile(r"total forces: (-?\d+)\s*$")
FORCE_CURRENT_RE = re.compile(r">force_current:(-?\d+(?:\.\d+)?)")
SET_DEFAULT_SPRING_RE = re.compile(r"SET_DEFAULT_SPRING: (\d+) (\d+) (\d+)\s*$")
MASK_CMD_RE = re.compile(
    r"(PLAY_FORCE|STOP_FORCE|DOWNLOAD_FORCE|REFRESH_FORCE|FIXED_TIME_LOOP): (\d+)\s*$")
SIMPLE_CMDS = (
    "DEFAULT_SPRING_ON", "DEFAULT_SPRING_OFF", "SET_DEAD_BAND",
    "CHANGE_MODE_TO_DRIVING_FORCE_PRO", "CHANGE_WHEEL_RANGE_TO_200_DEGREES",
    "CHANGE_WHEEL_RANGE_TO_900_DEGREES", "CHANGE_DEVICE_MODE", "REVERT_IDENTITY",
    "SWITCH_TO_G25_IDENTITY_WITH_USB_DETACH", "WHEEL_RANGE_CHANGE", "SET_RPM_LEDS",
)
SIMPLE_CMD_RE = re.compile(r"(" + "|".join(SIMPLE_CMDS) + r")\s*$")
UNKNOWN_CMD_RE = re.compile(r"Unknown (extended )?command: (\d+)\s*$")
MOTOR_RE = re.compile(r"Motor (enabled|disabled)\s*$")
PID_RE = re.compile(r"PID parameters updated: P=(-?[\d.]+), I=(-?[\d.]+), D=(-?[\d.]+)")
LED_MODE_RE = re.compile(r"LED mode set to: (\d+)\s*$")
RST_RE = re.compile(r"rst:(0x[0-9a-fA-F]+) \(([A-Z_0-9]+)\)")

HOMING_STAGES = {
    "Starting homing procedure": "start",
    "Homing task started": "task_started",
    "Moving to left limit": "moving_left",
    "Moving to right limit": "moving_right",
}


def _header(line: str):
    """Return (level, ts_ms, tag, msg, garbled) using the LAST header in line.

    If another task's output was glued in front of a header we still parse the
    trailing well-formed message; ``garbled`` is True when there was junk
    before the header or more than one header in the line.
    """
    matches = list(HEADER_RE.finditer(line))
    if not matches:
        return None
    m = matches[-1]
    garbled = len(matches) > 1 or bool(line[:m.start()].strip())
    return m.group(1), int(m.group(2)), m.group(3), line[m.end():], garbled


def parse_line(line: str) -> dict:
    """Parse one log line into an event dict. Never raises."""
    try:
        return _parse(line)
    except Exception as exc:  # pragma: no cover - defensive
        return {"type": "raw", "line": line, "error": str(exc)}


def _parse(line: str) -> dict:
    ev: dict = {"type": "raw", "line": line}
    m = RST_RE.search(line)
    if m:
        return {"type": "reset", "line": line, "code": m.group(1), "reason": m.group(2)}
    if line.startswith("ESP-ROM:"):
        return {"type": "boot", "line": line, "stage": "rom"}
    m = FORCE_CURRENT_RE.search(line)
    if m and not HEADER_RE.search(line):
        return {"type": "force_current", "line": line, "value": float(m.group(1))}

    h = _header(line)
    if h is None:
        if "Starting G27 Racing Wheel emulation" in line:
            return {"type": "boot", "line": line, "stage": "app"}
        return ev
    level, ts, tag, msg, garbled = h
    ev.update(level=level, ts=ts, tag=tag, msg=msg, garbled=garbled)

    if tag == "g27_wheel":
        m = SHIFTER_RE.search(msg)
        if m:
            g = [int(x) for x in m.groups()]
            gears = {"1": g[4], "2": g[5], "3": g[6], "4": g[7], "5": g[8], "6": g[9], "R": g[10]}
            ev.update(type="shifter", x=g[0], y=g[1], down=g[2], neutral=g[3],
                      gears=gears, buttons=g[11], gear=gear_from_flags(gears))
            return ev
        if msg.startswith("Shifter:"):
            ev["type"] = "garbled"
            return ev
        m = SET_DEFAULT_SPRING_RE.search(msg)
        if m:
            ev.update(type="ffb_cmd", cmd="SET_DEFAULT_SPRING",
                      args=[int(x) for x in m.groups()])
            return ev
        m = MASK_CMD_RE.search(msg)
        if m:
            ev.update(type="ffb_cmd", cmd=m.group(1), mask=int(m.group(2)))
            return ev
        m = UNKNOWN_CMD_RE.search(msg)
        if m:
            ev.update(type="ffb_cmd", cmd="UNKNOWN_EXTENDED" if m.group(1) else "UNKNOWN",
                      value=int(m.group(2)))
            return ev
        m = SIMPLE_CMD_RE.match(msg)
        if m:
            ev.update(type="ffb_cmd", cmd=m.group(1))
            return ev
        if msg.startswith("Starting wheel homing"):
            ev.update(type="homing", stage="requested")
            return ev
        if "G27 Racing Wheel Emulation" in msg or msg.startswith("TinyUSB initialized") \
                or msg.startswith("Wheel task started"):
            ev.update(type="boot", stage="app")
            return ev
        return ev

    if tag == "BTN_CTRL":
        m = BTN_RE.search(msg)
        if m:
            ev.update(type="buttons", pl=int(m.group(1)), state=int(m.group(2), 16))
        elif msg.startswith("Button controller"):
            ev["type"] = "garbled"
        return ev

    if tag == "wheel_ctrl":
        if msg.startswith("Wheel controller not initialized"):
            ev.update(type="wheel_status", status="not_initialized")
            return ev
        m = RANGE_RE.search(msg)
        if m:
            ev.update(type="wheel_range", degrees=int(m.group(1)),
                      normalized=float(m.group(2)))
            return ev
        for prefix, stage in HOMING_STAGES.items():
            if msg.startswith(prefix):
                ev.update(type="homing", stage=stage)
                return ev
        for rx, stage, key in ((LEFT_LIMIT_RE, "left_limit", "left"),
                               (RIGHT_LIMIT_RE, "right_limit", "right"),
                               (MOVE_CENTER_RE, "moving_center", "center"),
                               (REACHED_CENTER_RE, "reached_center", "position")):
            m = rx.search(msg)
            if m:
                ev.update(type="homing", stage=stage, **{key: int(m.group(1))})
                return ev
        m = HOMING_DONE_RE.search(msg)
        if m:
            left, right, center, rng = (int(x) for x in m.groups())
            ev.update(type="homing", stage="complete", left=left, right=right,
                      center=center, range=rng)
            return ev
        m = MOTOR_RE.search(msg)
        if m:
            ev.update(type="motor", enabled=m.group(1) == "enabled")
            return ev
        m = PID_RE.search(msg)
        if m:
            ev.update(type="pid", p=float(m.group(1)), i=float(m.group(2)),
                      d=float(m.group(3)))
            return ev
        return ev

    if tag == "ffb":
        m = FORCE_EVAL_RE.search(msg)
        if m:
            ev.update(type="force_eval", slot=int(m.group(1)), force=m.group(2))
            return ev
        m = TOTAL_FORCES_RE.search(msg)
        if m:
            ev.update(type="ffb_total", value=int(m.group(1)))
            return ev
        return ev

    if tag == "LED_CTRL":
        m = LED_MODE_RE.search(msg)
        if m:
            ev.update(type="led_mode", mode=int(m.group(1)))
        return ev

    if tag in ("boot", "cpu_start", "app_init", "main_task"):
        ev.update(type="boot", stage=tag)
        return ev
    return ev


def gear_from_flags(gears: dict) -> str:
    for name in ("R", "1", "2", "3", "4", "5", "6"):
        if gears.get(name):
            return name
    return "N"


class Telemetry:
    """Aggregated firmware state built from parsed UART events."""

    def __init__(self, ring_size: int = 2000) -> None:
        self.lines: deque = deque(maxlen=ring_size)
        self.seq = 0
        self.last_ts: int | None = None
        self.max_ts: int | None = None
        self.last_line_time: float | None = None
        self.shifter: dict | None = None
        self.button_ctrl: dict = {}
        self.wheel_range: dict | None = None
        self.homing: dict = {"stage": None, "events": []}
        self.wheel_not_initialized = 0
        self.ffb_events: deque = deque(maxlen=50)
        self.ffb_counts: dict = {}
        self.force_eval: dict = {}
        self.force_current: float | None = None
        self.resets: list = []
        self.boot_seen = False
        self.motor: bool | None = None
        self.parsed = 0
        self.garbled = 0
        self.unparsed = 0

    def feed(self, line: str, now: float | None = None) -> dict:
        now = time.time() if now is None else now
        ev = parse_line(line)
        self.seq += 1
        self.lines.append({"seq": self.seq, "t": now, "line": line, "type": ev["type"]})
        self.last_line_time = now
        self.apply(ev, now)
        return ev

    def apply(self, ev: dict, now: float) -> None:
        typ = ev["type"]
        ts = ev.get("ts")
        if ts is not None and not ev.get("garbled"):
            # A big backwards jump of the uptime counter means the ESP32 rebooted.
            if self.max_ts is not None and ts + 5000 < self.max_ts and ts < 3000:
                self.resets.append({"t": now, "reason": "uptime_regressed",
                                    "from_ms": self.max_ts, "to_ms": ts})
                self.max_ts = ts
            self.last_ts = ts
            self.max_ts = ts if self.max_ts is None else max(self.max_ts, ts)
        if ev.get("garbled"):
            self.garbled += 1
        if typ == "raw":
            self.unparsed += 1
            return
        if typ == "garbled":
            self.garbled += 1
            return
        self.parsed += 1
        if typ == "shifter":
            self.shifter = {k: ev[k] for k in ("x", "y", "down", "neutral", "gears", "buttons", "gear")}
            self.shifter["t"] = now
            self.shifter["ts"] = ts
        elif typ == "buttons":
            self.button_ctrl[str(ev["pl"])] = {"state": ev["state"], "t": now, "ts": ts}
        elif typ == "wheel_range":
            self.wheel_range = {"degrees": ev["degrees"], "normalized": ev["normalized"], "t": now}
        elif typ == "homing":
            info = {k: v for k, v in ev.items() if k not in ("type", "line", "msg", "level", "tag", "garbled")}
            info["t"] = now
            self.homing["stage"] = ev["stage"]
            self.homing["events"] = (self.homing["events"] + [info])[-20:]
            if ev["stage"] == "complete":
                self.homing["result"] = {k: ev[k] for k in ("left", "right", "center", "range")}
        elif typ == "wheel_status":
            self.wheel_not_initialized += 1
        elif typ == "ffb_cmd":
            self.ffb_counts[ev["cmd"]] = self.ffb_counts.get(ev["cmd"], 0) + 1
            self.ffb_events.append({k: v for k, v in ev.items()
                                    if k in ("cmd", "mask", "args", "value", "ts")} | {"t": now})
        elif typ == "force_eval":
            self.force_eval[str(ev["slot"])] = {"force": ev["force"], "t": now}
        elif typ == "force_current":
            self.force_current = ev["value"]
        elif typ == "reset":
            self.resets.append({"t": now, "reason": ev["reason"], "code": ev["code"]})
            self.max_ts = None
        elif typ == "boot":
            self.boot_seen = True
        elif typ == "motor":
            self.motor = ev["enabled"]

    def lines_since(self, seq: int) -> list:
        return [entry for entry in self.lines if entry["seq"] > seq]

    def snapshot(self) -> dict:
        return {
            "uptime_ms": self.last_ts,
            "max_uptime_ms": self.max_ts,
            "last_line_time": self.last_line_time,
            "shifter": self.shifter,
            "button_ctrl": self.button_ctrl,
            "wheel_range": self.wheel_range,
            "homing": self.homing,
            "wheel_not_initialized": self.wheel_not_initialized,
            "ffb_events": list(self.ffb_events)[-15:],
            "ffb_counts": self.ffb_counts,
            "force_eval": self.force_eval,
            "force_current": self.force_current,
            "resets": self.resets[-10:],
            "stats": {"lines": self.seq, "parsed": self.parsed,
                      "garbled": self.garbled, "unparsed": self.unparsed},
        }
