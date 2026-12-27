"""HTTP API tests against a fake sysfs/dev tree (no real device, UART disabled,
no forces can be sent because no writable FFB backend exists)."""
import os
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer

from g27ui.server import make_app
from g27ui.service import WheelService

from . import fakefs


class ServerTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        sys_root, dev_root = fakefs.build(self.tmp.name)
        # make the fake hidraw/sysfs nodes read-only to mimic the real permissions
        os.chmod(os.path.join(dev_root, "hidraw5"), 0o400)
        self.svc = WheelService(os.path.join(self.tmp.name, "config.json"), sys_root, dev_root,
                                uart_enabled=False)
        self.client = TestClient(TestServer(make_app(self.svc)))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        self.tmp.cleanup()

    async def test_index_and_static(self):
        r = await self.client.get("/")
        self.assertEqual(r.status, 200)
        self.assertIn("G27 Runtime", await r.text())
        for f in ("app.js", "style.css"):
            self.assertEqual((await self.client.get(f"/static/{f}")).status, 200)

    async def test_status_shape(self):
        r = await self.client.get("/api/status")
        self.assertEqual(r.status, 200)
        data = await r.json()
        for key in ("live", "sysfs", "telemetry", "uart", "ffb", "capabilities", "devices"):
            self.assertIn(key, data)
        self.assertEqual(data["sysfs"]["range"]["value"], "900")
        self.assertEqual(data["sysfs"]["leds"]["mask"], 0b10)
        self.assertEqual(len(data["buttons_meta"]), 23)
        self.assertFalse(data["live"]["connected"])  # fake event node is not a real evdev

    async def test_unavailable_actions_return_409_with_udev(self):
        if os.geteuid() == 0:
            self.skipTest("root can write anything")
        r = await self.client.post("/api/ffb/raw", json={"hex": "f3 00 00 00 00 00 00"})
        self.assertEqual(r.status, 409)
        self.assertIn("udev_rules", await r.json())
        r = await self.client.post("/api/ffb/constant", json={"level": 20})
        self.assertEqual(r.status, 409)
        r = await self.client.post("/api/ffb/effect", json={"type": "spring", "strength": 25})
        self.assertEqual(r.status, 409)

    async def test_bad_input(self):
        r = await self.client.post("/api/ffb/raw", json={"hex": "zz"})
        self.assertEqual(r.status, 400)
        r = await self.client.post("/api/range", json={})
        self.assertEqual(r.status, 400)
        r = await self.client.post("/api/config/mapping", json={"axes": {"throttle": "ABS_FOO"}})
        self.assertEqual(r.status, 400)

    async def test_mapping_persisted(self):
        r = await self.client.post("/api/config/mapping", json={"axes": {"clutch": "ABS_RZ"},
                                                                 "invert": {"clutch": False}})
        self.assertEqual(r.status, 200)
        with open(self.svc.config_path) as fh:
            self.assertIn("ABS_RZ", fh.read())

    async def test_stop_always_ok(self):
        r = await self.client.post("/api/ffb/stop", json={})
        self.assertEqual(r.status, 200)
        self.assertTrue((await r.json())["ok"])

    async def test_other_endpoints(self):
        for path in ("/api/state", "/api/devices", "/api/telemetry", "/api/uart/log?n=10",
                     "/api/udev", "/api/config"):
            r = await self.client.get(path)
            self.assertEqual(r.status, 200, path)
        self.assertIn("uaccess", await (await self.client.get("/api/udev")).text())

    async def test_websocket_stream(self):
        ws = await self.client.ws_connect("/ws")
        msg = await ws.receive_json(timeout=3)
        self.assertEqual(msg["type"], "state")
        self.assertIn("live", msg)
        self.assertIn("capabilities", msg)
        await ws.send_json({"cmd": "stop"})
        for _ in range(10):
            m = await ws.receive_json(timeout=3)
            if m["type"] == "ack":
                break
        self.assertEqual(m["type"], "ack")
        await ws.close()


if __name__ == "__main__":
    unittest.main()
