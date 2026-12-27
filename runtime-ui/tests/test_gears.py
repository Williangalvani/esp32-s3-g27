"""Gear detection from evdev keys (gears 1-6 and reverse on B23 / 0x2C6)."""
import os
import tempfile
import time
import unittest
from types import SimpleNamespace

from g27ui.service import BUTTONS, GEAR_KEYS, WheelService

from . import fakefs


class GearTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        sys_root, dev_root = fakefs.build(self.tmp.name)
        self.svc = WheelService(os.path.join(self.tmp.name, "config.json"), sys_root, dev_root,
                                uart_enabled=False)

    def tearDown(self):
        self.tmp.cleanup()

    def gear_with(self, *pressed):
        self.svc.evdev = SimpleNamespace(keys={c: 1 for c in pressed}, abs={}, events=0)
        return self.svc.live()

    def test_reverse_key_is_a_gear(self):
        self.assertEqual(GEAR_KEYS[0x2C6], "R")
        live = self.gear_with(0x2C6)
        self.assertEqual(live["gear"], "R")
        self.assertEqual(live["buttons"]["B23"], 1)

    def test_forward_gears(self):
        for code, gear in ((0x12C, "1"), (0x12D, "2"), (0x12E, "3"), (0x12F, "4"), (0x2C0, "5"), (0x2C1, "6")):
            self.assertEqual(self.gear_with(code)["gear"], gear)

    def test_neutral_and_disconnected(self):
        self.assertEqual(self.gear_with()["gear"], "N")
        self.svc.evdev = None
        self.assertIsNone(self.svc.live()["gear"])

    def test_reverse_without_uart_telemetry(self):
        # No UART shifter telemetry at all (debug logs off): R still comes from evdev.
        self.assertIsNone(self.svc.telemetry.shifter)
        self.assertEqual(self.gear_with(0x2C6)["gear"], "R")

    def test_uart_fallback_still_works(self):
        self.svc.telemetry.shifter = {"gear": "R", "t": time.time()}
        self.assertEqual(self.gear_with()["gear"], "R")

    def test_b23_label(self):
        label = {code: desc for code, _, desc in BUTTONS}[0x2C6]
        self.assertEqual(label, "Marcha R (ré)")


if __name__ == "__main__":
    unittest.main()
