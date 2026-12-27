import os
import tempfile
import unittest

from g27ui import discovery

from . import fakefs


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = self.tmp.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_full_device(self):
        sys_root, dev_root = fakefs.build(self.root)
        snap = discovery.discover(sys_root, dev_root)
        self.assertTrue(snap["connected"])
        p = snap["paths"]
        self.assertEqual(p["event"], os.path.join(dev_root, "input/event20"))
        self.assertEqual(p["js"], os.path.join(dev_root, "input/js1"))
        self.assertEqual(p["hidraw"], os.path.join(dev_root, "hidraw5"))
        self.assertEqual(p["uart"], os.path.join(dev_root, "ttyACM2"))
        hid = snap["hid"]
        self.assertEqual(hid["driver"], "logitech")
        self.assertEqual(hid["uniq"], "G27-ESP32S3")
        self.assertEqual(hid["attrs"]["range"]["value"], "900")
        self.assertEqual(len(hid["leds"]), 5)
        self.assertEqual(hid["usb"]["devnum"], "23")
        self.assertEqual(len(snap["esp_jtag_ports"]), 1)
        self.assertTrue(snap["permissions"]["event"]["readable"])

    def test_disconnected(self):
        sys_root, dev_root = fakefs.build(self.root, with_wheel=False, uart_vendors=())
        snap = discovery.discover(sys_root, dev_root)
        self.assertFalse(snap["connected"])
        self.assertIsNone(snap["paths"]["event"])
        self.assertIsNone(snap["paths"]["uart"])
        self.assertIsNone(snap["permissions"]["event"])

    def test_never_picks_esp_jtag_port(self):
        sys_root, dev_root = fakefs.build(self.root, uart_vendors=(), jtag=True)
        self.assertIsNone(discovery.discover(sys_root, dev_root)["paths"]["uart"])

    def test_uart_preference_qinheng_first(self):
        sys_root, dev_root = fakefs.build(self.root, uart_vendors=("10c4", "1a86"))
        uart = discovery.find_uart(dev_root)
        self.assertIn("1a86", uart["by_id"])

    def test_uart_override(self):
        sys_root, dev_root = fakefs.build(self.root)
        snap = discovery.discover(sys_root, dev_root, uart_override=os.path.join(dev_root, "ttyACM0"))
        self.assertEqual(snap["paths"]["uart"], os.path.join(dev_root, "ttyACM0"))

    def test_identity_changes_on_replug(self):
        a = tempfile.TemporaryDirectory()
        b = tempfile.TemporaryDirectory()
        try:
            s1, d1 = fakefs.build(a.name, devnum="23")
            s2, d2 = fakefs.build(b.name, devnum="24", event="event21", hidraw="hidraw6", hid_num="0009")
            i1 = discovery.identity(discovery.discover(s1, d1))
            i2 = discovery.identity(discovery.discover(s2, d2))
            self.assertNotEqual(i1, i2)
            self.assertEqual(i1, discovery.identity(discovery.discover(s1, d1)))
        finally:
            a.cleanup()
            b.cleanup()

    def test_input_class_fallback(self):
        sys_root, dev_root = fakefs.build(self.root)
        found = discovery.scan_input_class(sys_root)
        self.assertEqual(found[0]["event"], "event20")

    def test_by_id_links(self):
        sys_root, dev_root = fakefs.build(self.root)
        links = discovery.by_id_links(dev_root)
        self.assertTrue(links["event"][0][0].endswith("-event-joystick"))
        self.assertTrue(links["hidraw"][0][1].endswith("hidraw5"))

    def test_perms_missing_path(self):
        self.assertFalse(discovery.perms(os.path.join(self.root, "nope"))["exists"])

    def test_readonly_attribute_detected(self):
        sys_root, dev_root = fakefs.build(self.root)
        hid = discovery.find_hid_devices(sys_root)[0]
        os.chmod(os.path.join(hid["sysfs"], "range"), 0o444)
        hid = discovery.find_hid_devices(sys_root)[0]
        if os.geteuid() != 0:
            self.assertFalse(hid["attrs"]["range"]["writable"])
        self.assertTrue(hid["attrs"]["range"]["readable"])


if __name__ == "__main__":
    unittest.main()
