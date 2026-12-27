"""Builders for Logitech "classic" 7-byte FFB output reports and Linux
``struct ff_effect`` / ``struct input_event`` packing, plus safety clamping.

References: Logitech Force Feedback Protocol V1.5 (images/protocol.pdf in the
firmware repo), linux/drivers/hid/hid-lg4ff.c, include/uapi/linux/input.h.
All functions here are pure (no I/O) so they are unit-testable.
"""
from __future__ import annotations

import struct

# ---------------------------------------------------------------- constants
CMD_DOWNLOAD = 0x00
CMD_DOWNLOAD_PLAY = 0x01
CMD_PLAY = 0x02
CMD_STOP = 0x03
CMD_DEFAULT_SPRING_ON = 0x04
CMD_DEFAULT_SPRING_OFF = 0x05
CMD_NORMAL_MODE = 0x08
CMD_SET_LED = 0x09
CMD_WATCHDOG = 0x0A
CMD_RAW_MODE = 0x0B
CMD_REFRESH = 0x0C
CMD_FIXED_LOOP = 0x0D
CMD_SET_DEFAULT_SPRING = 0x0E
CMD_SET_DEAD_BAND = 0x0F
EXTENDED = 0xF8

FT_CONSTANT = 0x00
FT_SPRING = 0x01
FT_DAMPER = 0x02
FT_AUTOCENTER = 0x03
FT_SAWTOOTH_UP = 0x04
FT_SAWTOOTH_DN = 0x05
FT_TRAPEZOID = 0x06
FT_RECTANGLE = 0x07
FT_VARIABLE = 0x08
FT_RAMP = 0x09
FT_SQUARE = 0x0A
FT_HIRES_SPRING = 0x0B
FT_HIRES_DAMPER = 0x0C
FT_HIRES_AUTOCENTER = 0x0D
FT_FRICTION = 0x0E

EXT_MODE_DFP = 0x01
EXT_RANGE_200 = 0x02
EXT_RANGE_900 = 0x03
EXT_DEVICE_MODE = 0x09
EXT_REVERT_IDENTITY = 0x0A
EXT_G25_DETACH = 0x10
EXT_G25_NODETACH = 0x11
EXT_RPM_LEDS = 0x12
EXT_RANGE = 0x81

SLOT_F0, SLOT_F1, SLOT_F2, SLOT_F3 = 0x1, 0x2, 0x4, 0x8

# Default hard cap for any force produced by this tool (fraction of full scale).
DEFAULT_MAX_FORCE = 0.6
NO_FORCE = 0x80

# ----------------------------------------------------------- safety helpers


def clamp(value: float, lo: float, hi: float) -> float:
    if value != value:  # NaN -> no force (0) when possible
        return 0 if lo <= 0 <= hi else lo
    return lo if value < lo else hi if value > hi else value


def clamp_fraction(value: float, max_force: float = DEFAULT_MAX_FORCE) -> float:
    """Clamp a signed force fraction (-1..1) to +-max_force."""
    m = clamp(abs(max_force), 0.0, 1.0)
    return clamp(float(value), -m, m)


def clamp_strength(value: float, max_force: float = DEFAULT_MAX_FORCE) -> float:
    """Clamp an unsigned strength fraction (0..1) to max_force."""
    return clamp(float(value), 0.0, clamp(abs(max_force), 0.0, 1.0))


def u8(v: float) -> int:
    return int(round(clamp(float(v), 0, 255)))


def level_byte(fraction: float, max_force: float = DEFAULT_MAX_FORCE) -> int:
    """Signed fraction -> protocol force level byte (0x80 = no force)."""
    f = clamp_fraction(fraction, max_force)
    return u8(NO_FORCE + f * 127)


def _pkt(*b: int) -> bytes:
    data = [u8(x) for x in b] + [0] * 7
    return bytes(data[:7])


def hexstr(pkt: bytes) -> str:
    return " ".join(f"{b:02x}" for b in pkt)


def parse_hex(text: str) -> bytes:
    """Parse '11 08 80 80 00 00 00', '0x11,0x08,...' or '110880...' into bytes."""
    t = text.replace(",", " ").replace(":", " ").replace("-", " ").strip()
    parts = t.split()
    if len(parts) == 1 and len(parts[0].removeprefix("0x")) > 2:
        s = parts[0].removeprefix("0x")
        if len(s) % 2:
            raise ValueError("odd number of hex digits")
        parts = [s[i:i + 2] for i in range(0, len(s), 2)]
    out = []
    for p in parts:
        p = p.lower().removeprefix("0x")
        if not p or len(p) > 2:
            raise ValueError(f"invalid byte {p!r}")
        out.append(int(p, 16))
    if len(out) != 7:
        raise ValueError(f"expected exactly 7 bytes, got {len(out)}")
    return bytes(out)


# ------------------------------------------------------- packet builders

def stop_all() -> bytes:
    return _pkt(0xF0 | CMD_STOP)


def stop_slots(mask: int) -> bytes:
    return _pkt(((mask & 0xF) << 4) | CMD_STOP)


def default_spring_off() -> bytes:
    """Autocenter off (as hid-lg4ff sends for magnitude 0)."""
    return _pkt(0xF0 | CMD_DEFAULT_SPRING_OFF)


def autocenter(magnitude: int) -> list[bytes]:
    """Packets hid-lg4ff sends for FF_AUTOCENTER (magnitude 0..0xffff)."""
    magnitude = int(clamp(magnitude, 0, 0xFFFF))
    if magnitude == 0:
        return [default_spring_off()]
    if magnitude <= 0xAAAA:
        expand_a = 0x0C * magnitude
        expand_b = 0x80 * magnitude
    else:
        expand_a = (0x0C * 0xAAAA) + 0x06 * (magnitude - 0xAAAA)
        expand_b = (0x80 * 0xAAAA) + 0xFF * (magnitude - 0xAAAA)
    expand_a >>= 1  # non-MOMO wheels
    return [_pkt(0xFE, 0x0D, expand_a // 0xAAAA, expand_a // 0xAAAA, expand_b // 0xAAAA),
            _pkt(0x14)]


def set_range(degrees: int) -> bytes:
    d = int(clamp(int(degrees), 40, 900))
    return _pkt(EXTENDED, EXT_RANGE, d & 0xFF, (d >> 8) & 0xFF)


def set_leds(mask: int) -> bytes:
    return _pkt(EXTENDED, EXT_RPM_LEDS, int(mask) & 0x1F)


def constant(fraction: float, max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    """Constant force in slot F0 exactly like hid-lg4ff (type 'variable' 0x08
    with L1 = level, which the firmware evaluates as a constant)."""
    x = level_byte(fraction, max_force)
    if x == NO_FORCE:
        return stop_slots(SLOT_F0)
    return _pkt((SLOT_F0 << 4) | CMD_DOWNLOAD_PLAY, FT_VARIABLE, x, NO_FORCE)


def spring(strength: float, deadband: int = 2, slot: int = SLOT_F1,
           hires: bool = True, max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    s = clamp_strength(strength, max_force)
    db = int(clamp(deadband, 0, 127))
    d1, d2 = u8(127 - db), u8(128 + db)
    clip = u8(s * 255)
    if hires:
        k = int(round(s * 15))
        return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, FT_HIRES_SPRING, d1, d2, (k << 4) | k, 0, clip)
    k = int(round(s * 7))
    return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, FT_SPRING, d1, d2, (k << 4) | k, 0, clip)


def damper(strength: float, slot: int = SLOT_F2, hires: bool = True,
           max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    s = clamp_strength(strength, max_force)
    k = int(round(s * (15 if hires else 7)))
    ft = FT_HIRES_DAMPER if hires else FT_DAMPER
    return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, ft, k, 0, k, 0, 0)


def friction(strength: float, slot: int = SLOT_F3,
             max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    s = clamp_strength(strength, max_force)
    k = u8(s * 255)
    return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, FT_FRICTION, k, k, k, 0, 0)


def triangle(amplitude: float, step: int = 4, loops_per_step: int = 1,
             slot: int = SLOT_F3, max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    """Sine-like periodic force: Trapezoid with T1=T2=0 is a triangle wave."""
    a = clamp_strength(amplitude, max_force)
    l1, l2 = u8(NO_FORCE + a * 127), u8(NO_FORCE - a * 127)
    t3 = int(clamp(loops_per_step, 0, 15))
    s = int(clamp(step, 1, 15))
    return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, FT_TRAPEZOID, l1, l2, 0, 0, (t3 << 4) | s)


def square(amplitude: float, half_period_loops: int = 100, periods: int = 0,
           slot: int = SLOT_F3, max_force: float = DEFAULT_MAX_FORCE) -> bytes:
    a = clamp_strength(amplitude, max_force)
    t = int(clamp(half_period_loops, 1, 0xFFFF))
    return _pkt((slot << 4) | CMD_DOWNLOAD_PLAY, FT_SQUARE, u8(a * 255), t & 0xFF,
                (t >> 8) & 0xFF, int(clamp(periods, 0, 255)))


# ------------------------------------------- raw packet safety inspection

BLOCKED_EXT = {EXT_MODE_DFP: "change mode to DFP", EXT_DEVICE_MODE: "change device mode",
               EXT_REVERT_IDENTITY: "revert identity flag",
               EXT_G25_DETACH: "switch identity + USB detach",
               EXT_G25_NODETACH: "switch identity"}


def describe(pkt: bytes) -> str:
    b0 = pkt[0]
    if b0 == EXTENDED:
        names = {EXT_RANGE: "WHEEL_RANGE_CHANGE", EXT_RPM_LEDS: "SET_RPM_LEDS",
                 EXT_RANGE_200: "RANGE_200", EXT_RANGE_900: "RANGE_900"}
        return "EXT " + names.get(pkt[1], BLOCKED_EXT.get(pkt[1], f"0x{pkt[1]:02x}"))
    cmd = b0 & 0x0F
    mask = b0 >> 4
    names = {0: "DOWNLOAD", 1: "DOWNLOAD_AND_PLAY", 2: "PLAY", 3: "STOP",
             4: "DEFAULT_SPRING_ON", 5: "DEFAULT_SPRING_OFF", 8: "NORMAL_MODE",
             9: "SET_LED", 0xA: "SET_WATCHDOG", 0xB: "RAW_MODE", 0xC: "REFRESH",
             0xD: "FIXED_TIME_LOOP", 0xE: "SET_DEFAULT_SPRING", 0xF: "SET_DEAD_BAND"}
    return f"{names.get(cmd, hex(cmd))} slots=0x{mask:x}" + (
        f" type=0x{pkt[1]:02x}" if cmd in (0, 1) else "")


def inspect_raw(pkt: bytes, max_force: float = DEFAULT_MAX_FORCE) -> dict:
    """Validate a raw 7-byte packet. Returns dict with:
    blocked (reason or None), packet (possibly clamped), clamped (bool),
    is_force (starts/changes a force -> needs watchdog)."""
    if len(pkt) != 7:
        raise ValueError("packet must be 7 bytes")
    p = bytearray(pkt)
    b0 = p[0]
    res = {"blocked": None, "clamped": False, "is_force": False}
    if b0 == EXTENDED:
        if p[1] in BLOCKED_EXT:
            res["blocked"] = f"extended command 0x{p[1]:02x} ({BLOCKED_EXT[p[1]]}) can detach/re-identify the device"
    else:
        cmd = b0 & 0x0F
        if cmd == CMD_WATCHDOG and p[1]:
            res["blocked"] = "SET_WATCHDOG makes the device reset when no report arrives (would re-home the wheel)"
        elif cmd == CMD_RAW_MODE:
            res["blocked"] = "RAW_MODE changes the input report format"
        elif cmd in (CMD_DOWNLOAD, CMD_DOWNLOAD_PLAY):
            res["is_force"] = cmd == CMD_DOWNLOAD_PLAY
            _clamp_force_params(p, max_force)
        elif cmd == CMD_PLAY:
            res["is_force"] = True
    res["clamped"] = bytes(p) != bytes(pkt)
    res["packet"] = bytes(p)
    return res


def _clamp_level(b: int, max_force: float) -> int:
    m = clamp(max_force, 0, 1)
    lim = int(127 * m)
    lo = 0 if m >= 1 else NO_FORCE - lim
    return int(clamp(b, lo, NO_FORCE + lim))


def _clamp_force_params(p: bytearray, max_force: float) -> None:
    ft = p[1]
    cap = u8(255 * clamp(max_force, 0, 1))
    if ft == FT_CONSTANT:
        for i in (2, 3, 4, 5):
            p[i] = _clamp_level(p[i], max_force)
    elif ft == FT_VARIABLE:
        for i in (2, 3):
            p[i] = _clamp_level(p[i], max_force)
    elif ft in (FT_SAWTOOTH_UP, FT_SAWTOOTH_DN):
        for i in (2, 3, 4):
            p[i] = _clamp_level(p[i], max_force)
    elif ft in (FT_TRAPEZOID, FT_RECTANGLE, FT_RAMP):
        for i in (2, 3):
            p[i] = _clamp_level(p[i], max_force)
    elif ft in (FT_SPRING, FT_HIRES_SPRING):
        p[6] = min(p[6], cap)
    elif ft in (FT_AUTOCENTER, FT_HIRES_AUTOCENTER, FT_FRICTION):
        p[4] = min(p[4], cap)
    elif ft == FT_SQUARE:
        p[2] = min(p[2], cap)


# ------------------------------------------------ linux input structs

EV_SYN, EV_KEY, EV_ABS, EV_FF = 0x00, 0x01, 0x03, 0x15
SYN_REPORT, SYN_DROPPED = 0, 3
FF_RUMBLE, FF_PERIODIC, FF_CONSTANT, FF_SPRING = 0x50, 0x51, 0x52, 0x53
FF_FRICTION, FF_DAMPER, FF_INERTIA, FF_RAMP = 0x54, 0x55, 0x56, 0x57
FF_SQUARE, FF_TRIANGLE, FF_SINE = 0x58, 0x59, 0x5A
FF_GAIN, FF_AUTOCENTER = 0x60, 0x61
FF_NAMES = {FF_RUMBLE: "FF_RUMBLE", FF_PERIODIC: "FF_PERIODIC", FF_CONSTANT: "FF_CONSTANT",
            FF_SPRING: "FF_SPRING", FF_FRICTION: "FF_FRICTION", FF_DAMPER: "FF_DAMPER",
            FF_INERTIA: "FF_INERTIA", FF_RAMP: "FF_RAMP", FF_SQUARE: "FF_SQUARE",
            FF_TRIANGLE: "FF_TRIANGLE", FF_SINE: "FF_SINE", FF_GAIN: "FF_GAIN",
            FF_AUTOCENTER: "FF_AUTOCENTER"}

DIR_RIGHT = 0x4000  # 90 degrees: positive level pushes towards +X on wheels
PTR = struct.calcsize("P")
INPUT_EVENT = struct.Struct("@llHHi")
_HDR = struct.Struct("<HhHHHHH")  # type,id,direction,trigger(2),replay(2) = 14 bytes
_UNION_OFF = (_HDR.size + PTR - 1) // PTR * PTR  # union is pointer-aligned
_PERIODIC_SIZE = ((18 + 2 + 4 + PTR - 1) // PTR * PTR) + PTR
UNION_SIZE = max(_PERIODIC_SIZE, 24)
FF_EFFECT_SIZE = _UNION_OFF + UNION_SIZE


def _ioc(direction: int, typ: int, nr: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (typ << 8) | nr


IOC_WRITE, IOC_READ = 1, 2
EVIOCSFF = _ioc(IOC_WRITE, ord("E"), 0x80, FF_EFFECT_SIZE)
EVIOCRMFF = _ioc(IOC_WRITE, ord("E"), 0x81, 4)
EVIOCGEFFECTS = _ioc(IOC_READ, ord("E"), 0x84, 4)


def EVIOCGBIT(ev: int, length: int) -> int:
    return _ioc(IOC_READ, ord("E"), 0x20 + ev, length)


def EVIOCGABS(code: int) -> int:
    return _ioc(IOC_READ, ord("E"), 0x40 + code, 24)


def EVIOCGKEY(length: int) -> int:
    return _ioc(IOC_READ, ord("E"), 0x18, length)


def EVIOCGNAME(length: int) -> int:
    return _ioc(IOC_READ, ord("E"), 0x06, length)


def pack_effect(etype: int, union: bytes, effect_id: int = -1, direction: int = DIR_RIGHT,
                length_ms: int = 0, delay_ms: int = 0) -> bytes:
    hdr = _HDR.pack(etype, effect_id, direction & 0xFFFF, 0, 0,
                    int(clamp(length_ms, 0, 0xFFFF)), int(clamp(delay_ms, 0, 0xFFFF)))
    hdr += b"\0" * (_UNION_OFF - len(hdr))
    return hdr + union.ljust(UNION_SIZE, b"\0")[:UNION_SIZE]


def constant_effect(fraction: float, length_ms: int, max_force: float = DEFAULT_MAX_FORCE,
                    effect_id: int = -1) -> bytes:
    level = int(round(clamp_fraction(fraction, max_force) * 0x7FFF))
    union = struct.pack("<h4H", level, 0, 0, 0, 0)
    return pack_effect(FF_CONSTANT, union, effect_id, DIR_RIGHT, length_ms)


def condition_effect(etype: int, strength: float, length_ms: int,
                     max_force: float = DEFAULT_MAX_FORCE, deadband: int = 0) -> bytes:
    s = clamp_strength(strength, max_force)
    sat = int(round(s * 0xFFFF))
    coeff = int(round(s * 0x7FFF))
    cond = struct.pack("<HHhhHh", sat, sat, coeff, coeff, int(clamp(deadband, 0, 0xFFFF)), 0)
    return pack_effect(etype, cond + cond, -1, DIR_RIGHT, length_ms)


def periodic_effect(strength: float, period_ms: int, length_ms: int,
                    max_force: float = DEFAULT_MAX_FORCE, waveform: int = FF_SINE) -> bytes:
    mag = int(round(clamp_strength(strength, max_force) * 0x7FFF))
    body = struct.pack("<HHhhH4H", waveform, int(clamp(period_ms, 1, 0xFFFF)), mag, 0, 0, 0, 0, 0, 0)
    body = body.ljust(_PERIODIC_SIZE - PTR - 4, b"\0") + struct.pack("<I", 0) + b"\0" * PTR
    return pack_effect(FF_PERIODIC, body, -1, DIR_RIGHT, length_ms)


def input_event(etype: int, code: int, value: int) -> bytes:
    return INPUT_EVENT.pack(0, 0, etype, code, int(value))
