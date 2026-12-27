"""Explicit, user-requested hardware reset of the ESP32-S3 via the UART bridge.

This is the ONLY module in the package that touches modem control lines, and it
is only reached from ``WheelService.reset_esp32()``, which is only called by
``POST /api/reset-esp32``. Nothing else (discovery, the UART reader, open/close,
the WebSocket) may change DTR/RTS: a reset re-runs wheel homing, which
physically moves the wheel.

Dev-board auto-reset circuit (same as esptool's "hard reset"):

    DTR  RTS   ->  EN    IO0
     0    1        low   high   chip held in reset
     0    0        high  high   run, boots normally (SPI_FAST_FLASH_BOOT)
     1    0        high  low    would select ROM download mode -> never used

The pulse is TIOCMGET, TIOCMSET(DTR=0, RTS=1), hold 150 ms, TIOCMSET(DTR=0,
RTS=0). Each TIOCMSET sets both lines in one call (one SET_CONTROL_LINE_STATE
transfer on cdc_acm), and DTR stays deasserted the whole time, so IO0 is never
pulled low.

Read-only fd: the Linux tty layer does not check the file mode for modem-line
ioctls (``tty_ioctl`` -> ``tty_tiocmset`` has no FMODE_WRITE check, the same
reason ``tcsetattr`` already works on the reader's O_RDONLY fd), so the pulse
runs on a dup() of the reader's fd. If a kernel/driver ever refuses (EBADF,
EPERM, EACCES), ``reopen_rw`` is used to open a second O_RDWR fd while the
first one is still open. Because the port is already open, this does not run
the driver's activate path, so the lines do not change on open.
"""
from __future__ import annotations

import asyncio
import errno
import fcntl
import os
import struct
import termios

HOLD_S = 0.150
TIOCM_DTR = termios.TIOCM_DTR
TIOCM_RTS = termios.TIOCM_RTS
# errnos that mean "this fd may not change modem lines" -> retry on an O_RDWR fd
FD_MODE_ERRNOS = (errno.EBADF, errno.EPERM, errno.EACCES)

# Looked up at call time so tests can patch them (never touch real hardware).
_ioctl = fcntl.ioctl
_sleep = asyncio.sleep
_close = os.close


def get_modem_bits(fd: int) -> int:
    return struct.unpack("i", _ioctl(fd, termios.TIOCMGET, struct.pack("i", 0)))[0]


def set_modem_bits(fd: int, bits: int) -> None:
    _ioctl(fd, termios.TIOCMSET, struct.pack("i", bits))


def _assert_reset(fd: int) -> tuple[int, int]:
    """DTR=0, RTS=1 (EN low). Returns (bits_before, bits_with_both_released)."""
    before = get_modem_bits(fd)
    released = before & ~(TIOCM_DTR | TIOCM_RTS)
    set_modem_bits(fd, released | TIOCM_RTS)
    return before, released


async def pulse_reset(fd: int, *, reopen_rw=None, hold_s: float = HOLD_S) -> dict:
    """Hold the ESP32 in reset through RTS for ``hold_s`` seconds, then release it.

    RTS is always released (``finally``), even if the wait is cancelled.
    """
    method = "ioctl on read-only fd"
    extra_fd = None
    try:
        try:
            before, released = _assert_reset(fd)
        except OSError as exc:
            if reopen_rw is None or exc.errno not in FD_MODE_ERRNOS:
                raise
            # Nothing changed yet (the first TIOCMGET/TIOCMSET failed): retry on O_RDWR.
            extra_fd = reopen_rw()
            fd = extra_fd
            method = f"ioctl on temporary O_RDWR fd (read-only fd refused: {errno.errorcode.get(exc.errno, exc.errno)})"
            before, released = _assert_reset(fd)
        try:
            await _sleep(hold_s)
        finally:
            set_modem_bits(fd, released)
    finally:
        if extra_fd is not None:
            _close(extra_fd)
    return {"method": method, "hold_ms": round(hold_s * 1000),
            "modem_before": before, "modem_after": released,
            "dtr": False, "rts": False}
