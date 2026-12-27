"""Read-only UART log reader that never touches the modem control lines.

SAFETY: the ESP32-S3 dev board uses DTR/RTS for its auto-reset circuit. A reset
re-runs the wheel homing routine, which physically moves the wheel. Therefore:

* we never use pyserial (it toggles DTR/RTS on open/close by default);
* the port is opened with O_RDONLY | O_NOCTTY | O_NONBLOCK;
* termios is set to raw 8N1 with CLOCAL and *without* HUPCL, so closing the fd
  does not drop DTR/RTS;
* we never call TIOCMSET/TIOCMBIS/TIOCMBIC or any other modem-line ioctl;
* we never write a single byte to the port.

The single, deliberate exception lives in ``esp_reset.py``: the explicit
"Reset ESP32" action (POST /api/reset-esp32 only) pulses RTS on a dup() of this
fd. Nothing in this module ever changes the modem lines.

Note: the Linux tty layer itself asserts DTR+RTS together (one USB control
transfer on cdc_acm) on the first open of the port if they were dropped. Both
lines changing at the same time does not trigger the ESP32 auto-reset circuit.
The fd is kept open for the whole server lifetime to avoid repeated opens.
"""
from __future__ import annotations

import os
import termios

BAUD = termios.B115200


def open_readonly(path: str) -> int:
    """Open a tty for reading without changing modem lines. Returns an fd."""
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        configure_raw(fd)
    except Exception:
        os.close(fd)
        raise
    return fd


def configure_raw(fd: int) -> None:
    attrs = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attrs
    # raw input: no translation, no flow control
    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
               | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON
               | termios.IXOFF | termios.IXANY | termios.INPCK)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG
               | termios.IEXTEN)
    # 8N1, receiver on, ignore modem status, and DO NOT hang up on close
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.HUPCL)
    if hasattr(termios, "CRTSCTS"):
        cflag &= ~termios.CRTSCTS
    cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
    cc = list(cc)
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, BAUD, BAUD, cc])


class LineSplitter:
    """Accumulates bytes and yields complete text lines (tolerant decoding)."""

    MAX_LINE = 4096

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> list[str]:
        self._buf.extend(data)
        out: list[str] = []
        while True:
            idx = -1
            for sep in (b"\n", b"\r"):
                i = self._buf.find(sep)
                if i != -1 and (idx == -1 or i < idx):
                    idx = i
            if idx == -1:
                break
            raw = bytes(self._buf[:idx])
            del self._buf[:idx + 1]
            if raw:
                out.append(_clean(raw))
        if len(self._buf) > self.MAX_LINE:
            out.append(_clean(bytes(self._buf)))
            self._buf.clear()
        return [line for line in out if line]


def _clean(raw: bytes) -> str:
    text = raw.decode("utf-8", errors="replace")
    # strip ANSI colour sequences that ESP-IDF may emit
    out = []
    i = 0
    while i < len(text):
        ch = text[i]
        if ch == "\x1b":
            j = i + 1
            if j < len(text) and text[j] == "[":
                j += 1
                while j < len(text) and not ("@" <= text[j] <= "~"):
                    j += 1
                i = j + 1
                continue
        if ch == "\t" or ch >= " ":
            out.append(ch)
        i += 1
    return "".join(out).rstrip()
