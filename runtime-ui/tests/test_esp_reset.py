"""Tests for the explicit ESP32 reset (RTS pulse) and POST /api/reset-esp32.

SAFETY: no test touches real hardware. Every modem-line ioctl and the hold
sleep go through ``esp_reset._ioctl`` / ``esp_reset._sleep`` which are patched
with a fake; the UART "port" is a regular file in a fake /dev tree and the
reader fd is the read end of a pipe.
"""
import asyncio
import errno
import glob
import logging
import os
import re
import struct
import tempfile
import termios
import time
import unittest
from unittest import mock

from aiohttp.test_utils import TestClient, TestServer

from g27ui import discovery, esp_reset, service as service_mod
from g27ui.server import make_app
from g27ui.service import WheelService

from . import fakefs

DTR, RTS = termios.TIOCM_DTR, termios.TIOCM_RTS
PKG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "g27ui")


class FakeModem:
    """Stands in for fcntl.ioctl + asyncio.sleep; records the exact sequence."""

    def __init__(self, bits=DTR | RTS, fail=None):
        self.bits = bits          # tty layer asserts DTR+RTS together on first open
        self.fail = dict(fail or {})  # fd -> errno raised on any ioctl
        self.log = []
        self.hold = None          # optional asyncio.Event to block inside the hold

    def ioctl(self, fd, req, arg, *rest):
        if fd in self.fail:
            raise OSError(self.fail[fd], os.strerror(self.fail[fd]))
        if req == termios.TIOCMGET:
            self.log.append(("get", fd))
            return struct.pack("i", self.bits)
        if req == termios.TIOCMSET:
            self.bits = struct.unpack("i", arg)[0]
            self.log.append(("set", fd, self.bits))
            return arg
        raise AssertionError(f"unexpected ioctl {req:#x}")

    async def sleep(self, seconds):
        self.log.append(("sleep", seconds, self.bits))
        if self.hold:
            await self.hold.wait()

    def sets(self):
        return [e for e in self.log if e[0] == "set"]


def patch_modem(test, modem):
    for name, fn in (("_ioctl", modem.ioctl), ("_sleep", modem.sleep)):
        p = mock.patch.object(esp_reset, name, fn)
        p.start()
        test.addCleanup(p.stop)


# ======================================================================= pulse
class PulseTests(unittest.IsolatedAsyncioTestCase):
    async def test_sequence_dtr_low_rts_pulse_150ms(self):
        m = FakeModem()
        patch_modem(self, m)
        res = await esp_reset.pulse_reset(7)
        self.assertEqual(m.log, [("get", 7), ("set", 7, RTS), ("sleep", 0.15, RTS), ("set", 7, 0)])
        # DTR is never asserted by any TIOCMSET (no ROM download / JTAG boot)
        self.assertTrue(all(not (bits & DTR) for _, _, bits in m.sets()))
        self.assertEqual(m.bits & (DTR | RTS), 0)
        self.assertEqual(res["hold_ms"], 150)
        self.assertFalse(res["dtr"])
        self.assertFalse(res["rts"])
        self.assertEqual(res["method"], "ioctl on read-only fd")

    async def test_other_bits_preserved(self):
        cts = termios.TIOCM_CTS  # input status bit reported by TIOCMGET
        m = FakeModem(bits=DTR | RTS | cts)
        patch_modem(self, m)
        await esp_reset.pulse_reset(3)
        self.assertEqual([b for _, _, b in m.sets()], [cts | RTS, cts])

    async def test_rts_released_even_if_cancelled_during_hold(self):
        m = FakeModem()
        patch_modem(self, m)

        async def cancelled(_):
            m.log.append(("sleep",))
            raise asyncio.CancelledError

        with mock.patch.object(esp_reset, "_sleep", cancelled):
            with self.assertRaises(asyncio.CancelledError):
                await esp_reset.pulse_reset(5)
        self.assertEqual(m.log[-1], ("set", 5, 0))

    async def test_fallback_to_rw_fd_when_readonly_fd_refused(self):
        m = FakeModem(fail={10: errno.EBADF})
        patch_modem(self, m)
        closed = []
        with mock.patch.object(esp_reset, "_close", closed.append):
            res = await esp_reset.pulse_reset(10, reopen_rw=lambda: 11)
        self.assertEqual(m.log, [("get", 11), ("set", 11, RTS), ("sleep", 0.15, RTS), ("set", 11, 0)])
        self.assertEqual(closed, [11])
        self.assertIn("O_RDWR", res["method"])

    async def test_unrelated_error_is_raised_without_touching_lines(self):
        m = FakeModem(fail={4: errno.ENOTTY})
        patch_modem(self, m)
        reopen = mock.Mock(return_value=99)
        with self.assertRaises(OSError):
            await esp_reset.pulse_reset(4, reopen_rw=reopen)
        reopen.assert_not_called()
        self.assertEqual(m.sets(), [])


# =================================================================== discovery
class JtagGuardTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sys_root, self.dev_root = fakefs.build(self.tmp.name)

    def _link(self, pattern):
        return glob.glob(os.path.join(self.dev_root, "serial/by-id", pattern))[0]

    def test_by_id_names(self):
        jtag = self._link("*Espressif*")
        uart = self._link("*1a86*")
        self.assertTrue(discovery.is_esp_jtag(jtag, None, self.sys_root, self.dev_root))
        self.assertTrue(discovery.is_esp_jtag(os.path.realpath(jtag), None, self.sys_root, self.dev_root))
        self.assertFalse(discovery.is_esp_jtag(os.path.realpath(uart), uart, self.sys_root, self.dev_root))

    def test_sysfs_vendor_303a(self):
        usb = os.path.join(self.sys_root, "devices/usb1/1-1")
        os.makedirs(os.path.join(usb, "1-1:1.0"))
        with open(os.path.join(usb, "idVendor"), "w") as fh:
            fh.write("303a\n")
        os.makedirs(os.path.join(self.sys_root, "class/tty/ttyACM9"))
        os.symlink(os.path.join(usb, "1-1:1.0"), os.path.join(self.sys_root, "class/tty/ttyACM9/device"))
        self.assertEqual(discovery.tty_usb_ids("/dev/ttyACM9", self.sys_root)[0], "303a")
        self.assertTrue(discovery.is_esp_jtag("/dev/ttyACM9", None, self.sys_root, self.dev_root))


# ===================================================================== HTTP API
class ResetApiTests(unittest.IsolatedAsyncioTestCase):
    uart_vendors = ("1a86",)
    uart_enabled = True
    uart_override = None

    async def asyncSetUp(self):
        quiet = logging.NullHandler()  # keep the expected "ESP32 reset via RTS" warning out of the output
        logging.getLogger("g27ui").addHandler(quiet)
        self.addCleanup(logging.getLogger("g27ui").removeHandler, quiet)
        self.tmp = tempfile.TemporaryDirectory()
        self.sys_root, self.dev_root = fakefs.build(self.tmp.name, uart_vendors=self.uart_vendors)
        # The UART reader gets the read end of a pipe instead of a real tty.
        self.pipe_r, self.pipe_w = os.pipe()
        p = mock.patch.object(service_mod, "open_readonly", lambda path: os.dup(self.pipe_r))
        p.start()
        self.addCleanup(p.stop)
        self.modem = FakeModem()
        patch_modem(self, self.modem)
        override = self.uart_override(self) if callable(self.uart_override) else None
        self.svc = WheelService(os.path.join(self.tmp.name, "config.json"), self.sys_root,
                                self.dev_root, uart_override=override,
                                uart_enabled=self.uart_enabled)
        self.svc._tty_users = lambda path: []
        self.client = TestClient(TestServer(make_app(self.svc)))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        os.close(self.pipe_r)
        os.close(self.pipe_w)
        self.tmp.cleanup()

    async def post_reset(self, **kw):
        if not kw:
            kw = {"json": {"confirm": True}}
        r = await self.client.post("/api/reset-esp32", **kw)
        return r.status, await r.json()


class ResetEndpointTests(ResetApiTests):
    async def test_reset_ok_uses_dup_of_reader_fd(self):
        reader_fd = self.svc.uart_fd
        self.assertIsNotNone(reader_fd)
        with mock.patch.object(self.svc.forces, "stop_all", wraps=self.svc.forces.stop_all) as stop:
            status, data = await self.post_reset()
        self.assertEqual(status, 200, data)
        self.assertTrue(data["ok"])
        self.assertEqual(data["port"], os.path.join(self.dev_root, "ttyACM2"))
        self.assertIn("usb-1a86", data["by_id"])
        self.assertEqual(data["fd"], "dup(reader fd)")
        self.assertTrue(data["waiting_reconnect"])
        stop.assert_called_once_with("esp32_reset")
        # exact pulse on a dup (not the reader fd itself), dup closed afterwards
        fds = {e[1] for e in self.modem.log if e[0] in ("get", "set")}
        self.assertEqual(len(fds), 1)
        used = fds.pop()
        self.assertNotEqual(used, reader_fd)
        self.assertEqual([e[0] for e in self.modem.log], ["get", "set", "sleep", "set"])
        self.assertEqual([b for _, _, b in self.modem.sets()], [RTS, 0])
        self.assertEqual(self.svc.uart_fd, reader_fd)
        os.fstat(reader_fd)  # reader still open
        self.assertEqual(self.svc.reset_status()["phase"], "waiting")
        self.assertEqual(self.svc.status()["esp_reset"]["port"], data["port"])

    async def test_temporary_open_when_reader_not_open(self):
        self.svc._close_uart("test")
        self.svc.uart_next_try = time.monotonic() + 60
        status, data = await self.post_reset()
        self.assertEqual(status, 200, data)
        self.assertEqual(data["fd"], "temporary read-only open")
        self.assertEqual(len(self.modem.sets()), 2)

    async def test_requires_explicit_confirm_json(self):
        cases = [{}, {"json": {}}, {"json": {"confirm": False}}, {"json": {"confirm": "yes"}},
                 {"data": '{"confirm": true}', "headers": {"Content-Type": "text/plain"}}]
        for kw in cases:
            r = await self.client.post("/api/reset-esp32", **kw)
            self.assertEqual(r.status, 400, kw)
            self.assertFalse((await r.json())["ok"])
        self.assertEqual(self.modem.log, [])

    async def test_get_and_other_paths_never_reset(self):
        self.assertEqual((await self.client.get("/api/reset-esp32")).status, 405)
        for path in ("/api/status", "/api/devices", "/api/state", "/api/uart/log", "/api/config"):
            self.assertEqual((await self.client.get(path)).status, 200)
        await self.client.post("/api/ffb/stop", json={})
        ws = await self.client.ws_connect("/ws")
        msg = await ws.receive_json(timeout=3)
        self.assertIn("esp_reset", msg)
        for cmd in ("reset", "reset_esp32", "reboot"):
            await ws.send_json({"cmd": cmd})
        await ws.receive_json(timeout=3)
        await ws.close()
        self.svc.rescan()
        self.assertEqual(self.modem.log, [])
        self.assertIsNone(self.svc.reset_status())

    async def test_refuses_when_port_used_by_other_process(self):
        self.svc._tty_users = lambda path: [{"pid": 4242, "comm": "esptool.py"}]
        status, data = await self.post_reset()
        self.assertEqual(status, 409)
        self.assertIn("esptool.py#4242", data["error"])
        self.assertEqual(self.modem.log, [])

    async def test_concurrent_reset_rejected(self):
        self.modem.hold = asyncio.Event()
        first = asyncio.create_task(self.post_reset())
        for _ in range(100):
            if self.modem.log:
                break
            await asyncio.sleep(0.01)
        self.assertEqual(self.svc.reset_status()["phase"], "resetting")
        status, data = await self.post_reset()
        self.assertEqual(status, 409)
        self.assertIn("andamento", data["error"])
        self.modem.hold.set()
        status, data = await first
        self.assertEqual(status, 200)
        self.assertEqual(len(self.modem.sets()), 2)

    async def test_io_error_reported_and_phase_error(self):
        self.modem.fail = {}
        orig = self.modem.ioctl

        def boom(fd, req, arg, *rest):
            if req == termios.TIOCMGET:
                raise OSError(errno.EIO, "Input/output error")
            return orig(fd, req, arg, *rest)

        with mock.patch.object(esp_reset, "_ioctl", boom):
            status, data = await self.post_reset()
        self.assertEqual(status, 500)
        self.assertFalse(data["ok"])
        self.assertEqual(self.svc.reset_status()["phase"], "error")

    async def test_reconnect_tracking(self):
        await self.post_reset()
        r = self.svc.reset_info
        prev = r["prev_ident"]
        self.svc._track_reset({"connected": True}, prev)      # not yet gone
        self.assertEqual(r["phase"], "waiting")
        self.assertTrue(self.svc._reset_waiting())             # -> fast rescans
        self.svc._track_reset({"connected": False}, (None,) * 6)
        self.assertTrue(r["saw_disconnect"])
        self.assertEqual(r["phase"], "waiting")
        self.svc._track_reset({"connected": True}, ("new",))
        self.assertEqual(r["phase"], "reconnected")
        self.assertIsNotNone(r["reconnected_after_s"])
        self.assertFalse(self.svc._reset_waiting())

    async def test_reconnect_by_ident_change_and_timeout(self):
        await self.post_reset()
        r = self.svc.reset_info
        self.svc._track_reset({"connected": True}, ("new devnum",))
        self.assertEqual(r["phase"], "reconnected")
        r.update(phase="waiting", saw_disconnect=False, at=time.time() - 999)
        self.svc._track_reset({"connected": False}, None)
        self.assertEqual(r["phase"], "timeout")

    async def test_rescan_detects_reenumeration(self):
        """End-to-end with the fake tree: G27 disappears, comes back with a new devnum."""
        await self.post_reset()
        hid_link = glob.glob(os.path.join(self.sys_root, "bus/hid/devices/*"))[0]
        target = os.readlink(hid_link)
        os.remove(hid_link)
        ev_dir = os.path.join(self.sys_root, "class/input/event20")
        ev_target = os.readlink(os.path.join(ev_dir, "device"))
        os.remove(os.path.join(ev_dir, "device"))
        for link in glob.glob(os.path.join(self.dev_root, "input/by-id/*")):
            os.rename(link, link + ".gone")
        self.svc.rescan()
        self.assertFalse(self.svc.snapshot["connected"])
        self.assertTrue(self.svc.reset_info["saw_disconnect"])
        os.symlink(target, hid_link)
        os.symlink(ev_target, os.path.join(ev_dir, "device"))
        with open(os.path.join(self.sys_root, "devices/usb5/5-4.4.4/devnum"), "w") as fh:
            fh.write("24\n")
        self.svc.rescan()
        self.assertTrue(self.svc.snapshot["connected"])
        self.assertEqual(self.svc.reset_status()["phase"], "reconnected")
        self.assertIsNotNone(self.svc.uart_fd)  # UART reader untouched throughout


class NoUartPortTests(ResetApiTests):
    uart_vendors = ()

    async def test_no_uart_port(self):
        status, data = await self.post_reset()
        self.assertEqual(status, 404)
        self.assertFalse(data["ok"])
        self.assertIn("UART", data["error"])
        self.assertEqual(self.modem.log, [])


class UartDisabledTests(ResetApiTests):
    uart_enabled = False

    async def test_uart_disabled(self):
        status, data = await self.post_reset()
        self.assertEqual(status, 409)
        self.assertIn("--no-uart", data["error"])
        self.assertEqual(self.modem.log, [])


class JtagOverrideTests(ResetApiTests):
    @staticmethod
    def uart_override(test):
        return glob.glob(os.path.join(test.dev_root, "serial/by-id/*Espressif*"))[0]

    async def test_refuses_native_usb_jtag_port(self):
        status, data = await self.post_reset()
        self.assertEqual(status, 409)
        self.assertIn("USB-JTAG", data["error"])
        self.assertEqual(self.modem.log, [])


# ============================================================ static guarantees
class OnlyExplicitPathTests(unittest.TestCase):
    def _sources(self):
        """(file name, source code with docstrings and comments stripped)."""
        for path in sorted(glob.glob(os.path.join(PKG, "*.py"))):
            with open(path) as fh:
                yield os.path.basename(path), re.sub(r'"""[\s\S]*?"""|#[^\n]*', "", fh.read())

    def test_modem_line_ioctls_only_in_esp_reset(self):
        pat = re.compile(r"\bTIOCM(SET|BIS|BIC|GET|_DTR|_RTS)\b|\bpyserial\b|^\s*import serial\b|"
                         r"\bsetDTR\b|\bsetRTS\b|\b0x541[5-8]\b", re.M)
        offenders = []
        for name, code in self._sources():
            if pat.search(code) and name != "esp_reset.py":
                offenders.append(name)
        self.assertEqual(offenders, [])

    def test_reset_reachable_only_from_post_endpoint(self):
        users = {name for name, src in self._sources() if re.search(r"\bpulse_reset\(", src)}
        self.assertEqual(users, {"esp_reset.py", "service.py"})
        callers = {name for name, src in self._sources() if re.search(r"\.reset_esp32\(", src)}
        self.assertEqual(callers, {"server.py"})
        with open(os.path.join(PKG, "server.py")) as fh:
            server = fh.read()
        self.assertEqual(re.findall(r'add_\w+\("(/api/reset[^"]*)"', server), ["/api/reset-esp32"])
        self.assertIn('add_post("/api/reset-esp32"', server)


if __name__ == "__main__":
    unittest.main()
