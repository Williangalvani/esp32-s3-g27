"""Low-level device I/O: evdev (input + FF ioctls), hidraw, sysfs attributes.

Pure stdlib (os, fcntl, struct). Nothing here sends a force by itself; FF
methods are only called by the ForceManager in response to user actions.
"""
from __future__ import annotations

import array
import errno
import fcntl
import os

from . import ffpackets as fp

ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ = 0x00, 0x01, 0x02, 0x03, 0x04, 0x05
ABS_HAT0X, ABS_HAT0Y = 0x10, 0x11
ABS_NAMES = {ABS_X: "ABS_X", ABS_Y: "ABS_Y", ABS_Z: "ABS_Z", ABS_RX: "ABS_RX",
             ABS_RY: "ABS_RY", ABS_RZ: "ABS_RZ", ABS_HAT0X: "ABS_HAT0X", ABS_HAT0Y: "ABS_HAT0Y"}
ABS_BY_NAME = {v: k for k, v in ABS_NAMES.items()}
KEY_MAX = 0x2FF


def _bits(buf: bytes) -> list[int]:
    out = []
    for i, byte in enumerate(buf):
        for b in range(8):
            if byte & (1 << b):
                out.append(i * 8 + b)
    return out


def errstr(exc: OSError) -> str:
    code = errno.errorcode.get(exc.errno, str(exc.errno)) if exc.errno else "?"
    return f"{code}: {exc.strerror or exc}"


class EvdevDevice:
    """An opened /dev/input/eventN with cached state."""

    def __init__(self, path: str) -> None:
        self.path = path
        self.writable = True
        try:
            self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_CLOEXEC)
        except PermissionError:
            self.writable = False
            self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
        self.name = self._ioctl_str(fp.EVIOCGNAME(256))
        self.abs: dict[int, int] = {}
        self.absinfo: dict[int, dict] = {}
        self.keys: dict[int, int] = {}
        self.key_codes = _bits(self._ioctl_buf(fp.EVIOCGBIT(fp.EV_KEY, KEY_MAX // 8 + 1), KEY_MAX // 8 + 1))
        self.abs_codes = _bits(self._ioctl_buf(fp.EVIOCGBIT(fp.EV_ABS, 8), 8))
        self.ff_bits = _bits(self._ioctl_buf(fp.EVIOCGBIT(fp.EV_FF, 16), 16))
        try:
            self.ff_effects = self._ioctl_int(fp.EVIOCGEFFECTS)
        except OSError:
            self.ff_effects = 0
        self.events = 0
        self.resync()

    # ------------------------------------------------------------ ioctl
    def _ioctl_buf(self, req: int, size: int) -> bytes:
        buf = bytearray(size)
        try:
            fcntl.ioctl(self.fd, req, buf, True)
        except OSError:
            return bytes(size)
        return bytes(buf)

    def _ioctl_str(self, req: int) -> str:
        return self._ioctl_buf(req, 256).split(b"\0", 1)[0].decode(errors="replace")

    def _ioctl_int(self, req: int) -> int:
        buf = array.array("i", [0])
        fcntl.ioctl(self.fd, req, buf, True)
        return buf[0]

    def resync(self) -> None:
        for code in self.abs_codes:
            raw = self._ioctl_buf(fp.EVIOCGABS(code), 24)
            vals = array.array("i", raw)
            self.abs[code] = vals[0]
            self.absinfo[code] = {"min": vals[1], "max": vals[2], "fuzz": vals[3],
                                  "flat": vals[4], "res": vals[5]}
        keybuf = self._ioctl_buf(fp.EVIOCGKEY(KEY_MAX // 8 + 1), KEY_MAX // 8 + 1)
        pressed = set(_bits(keybuf))
        self.keys = {c: int(c in pressed) for c in self.key_codes}

    # ------------------------------------------------------------- read
    def read_events(self) -> int:
        """Drain pending events into state. Raises OSError on unplug."""
        n = 0
        size = fp.INPUT_EVENT.size
        while True:
            try:
                data = os.read(self.fd, size * 64)
            except BlockingIOError:
                break
            if not data:
                break
            for off in range(0, len(data) - size + 1, size):
                _, _, typ, code, value = fp.INPUT_EVENT.unpack_from(data, off)
                n += 1
                if typ == fp.EV_ABS:
                    self.abs[code] = value
                elif typ == fp.EV_KEY:
                    self.keys[code] = value
                elif typ == fp.EV_SYN and code == fp.SYN_DROPPED:
                    self.resync()
        self.events += n
        return n

    # --------------------------------------------------------------- FF
    def ff_supported(self, code: int) -> bool:
        return code in self.ff_bits

    def upload(self, effect: bytes) -> int:
        buf = bytearray(effect)
        fcntl.ioctl(self.fd, fp.EVIOCSFF, buf, True)
        return int.from_bytes(buf[2:4], "little", signed=True)

    def erase(self, effect_id: int) -> None:
        fcntl.ioctl(self.fd, fp.EVIOCRMFF, effect_id)

    def write_event(self, typ: int, code: int, value: int) -> None:
        os.write(self.fd, fp.input_event(typ, code, value))

    def play(self, effect_id: int, count: int = 1) -> None:
        self.write_event(fp.EV_FF, effect_id, count)

    def stop(self, effect_id: int) -> None:
        self.write_event(fp.EV_FF, effect_id, 0)

    def set_gain(self, value: int) -> None:
        self.write_event(fp.EV_FF, fp.FF_GAIN, int(fp.clamp(value, 0, 0xFFFF)))

    def set_autocenter(self, value: int) -> None:
        self.write_event(fp.EV_FF, fp.FF_AUTOCENTER, int(fp.clamp(value, 0, 0xFFFF)))

    def close(self) -> None:
        # Closing the fd makes the kernel erase every effect uploaded through it.
        try:
            os.close(self.fd)
        except OSError:
            pass
        self.fd = -1

    def info(self) -> dict:
        return {"path": self.path, "name": self.name, "writable": self.writable,
                "ff_bits": [fp.FF_NAMES.get(b, hex(b)) for b in self.ff_bits],
                "ff_effects": self.ff_effects,
                "abs": {ABS_NAMES.get(c, hex(c)): self.absinfo.get(c) for c in self.abs_codes},
                "key_codes": [hex(c) for c in self.key_codes], "events": self.events}


class HidrawDevice:
    """Write-only use of /dev/hidrawN for raw 7-byte Logitech output reports."""

    def __init__(self, path: str) -> None:
        self.path = path
        self.fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK | os.O_CLOEXEC)

    def send(self, pkt: bytes) -> None:
        if len(pkt) != 7:
            raise ValueError("packet must be 7 bytes")
        # Device has no numbered reports: first byte is report id 0.
        os.write(self.fd, b"\x00" + bytes(pkt))

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass
        self.fd = -1


def read_attr(path: str) -> str | None:
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return None


def write_attr(path: str, value) -> None:
    """Write a sysfs attribute. Raises PermissionError/OSError to the caller."""
    with open(path, "w") as fh:
        fh.write(f"{value}\n")
