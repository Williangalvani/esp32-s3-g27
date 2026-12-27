"""ForceManager tests with fake devices: no real ioctl/write ever happens."""
import errno
import unittest

from g27ui import ffpackets as fp
from g27ui.forces import ForceError, ForceManager


class FakeEvdev:
    def __init__(self, ff_bits=(fp.FF_CONSTANT, fp.FF_GAIN, fp.FF_AUTOCENTER), writable=True):
        self.ff_bits = list(ff_bits)
        self.writable = writable
        self.uploaded = {}
        self.calls = []
        self.next_id = 0

    def ff_supported(self, code):
        return code in self.ff_bits

    def upload(self, effect):
        etype = int.from_bytes(effect[0:2], "little")
        if etype not in self.ff_bits:
            raise OSError(errno.EINVAL, "Invalid argument")
        eid = int.from_bytes(effect[2:4], "little", signed=True)
        if eid < 0:
            eid = self.next_id
            self.next_id += 1
        self.uploaded[eid] = effect
        self.calls.append(("upload", eid, etype))
        return eid

    def erase(self, eid):
        self.uploaded.pop(eid, None)
        self.calls.append(("erase", eid))

    def play(self, eid, count=1):
        self.calls.append(("play", eid, count))

    def stop(self, eid):
        self.calls.append(("stop", eid))

    def set_gain(self, v):
        self.calls.append(("gain", v))

    def set_autocenter(self, v):
        self.calls.append(("autocenter", v))


class FakeHidraw:
    def __init__(self):
        self.sent = []

    def send(self, pkt):
        assert len(pkt) == 7
        self.sent.append(bytes(pkt))


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class ForceManagerTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.fm = ForceManager(max_force=0.6, constant_timeout=3, effect_timeout=5, clock=self.clock)

    def test_no_backend_raises(self):
        with self.assertRaises(ForceError):
            self.fm.constant(0.2)
        with self.assertRaises(ForceError):
            self.fm.effect("spring", 0.25)
        with self.assertRaises(ForceError):
            self.fm.raw(fp.stop_all())

    def test_constant_is_clamped_and_watchdogged(self):
        ev = FakeEvdev()
        self.fm.attach(ev, None)
        res = self.fm.constant(1.0, duration=60)
        self.assertEqual(res["applied"], 0.6)
        self.assertTrue(res["clamped"])
        self.assertEqual(res["duration"], 3)          # capped to constant_timeout
        eid = ev.calls[0][1]
        effect = ev.uploaded[eid]
        self.assertEqual(int.from_bytes(effect[10:12], "little"), 3000)  # replay.length
        self.assertIn(("play", eid, 1), ev.calls)
        self.clock.t += 2.9
        self.assertEqual(self.fm.tick(), [])
        self.clock.t += 0.2
        self.assertEqual(self.fm.tick(), ["constant"])
        self.assertIn(("stop", eid), ev.calls)
        self.assertIn(("erase", eid), ev.calls)
        self.assertEqual(self.fm.active, {})

    def test_constant_update_reuses_effect_id(self):
        ev = FakeEvdev()
        self.fm.attach(ev, None)
        self.fm.constant(0.1)
        self.fm.constant(-0.2)
        ids = [c[1] for c in ev.calls if c[0] == "upload"]
        self.assertEqual(ids[0], ids[1])
        self.fm.constant(0)
        self.assertEqual(self.fm.active, {})

    def test_effect_falls_back_to_hidraw_when_kernel_rejects(self):
        ev, hr = FakeEvdev(), FakeHidraw()
        self.fm.attach(ev, hr)
        res = self.fm.effect("spring", 0.9)
        self.assertEqual(res["backend"], "hidraw")
        self.assertIn("EINVAL", res["evdev"])
        pkt = hr.sent[-1]
        self.assertEqual(pkt[1], fp.FT_HIRES_SPRING)
        self.assertLessEqual(pkt[6], round(0.6 * 255))   # clip capped
        self.clock.t += 6
        self.assertEqual(self.fm.tick(), ["spring"])
        self.assertEqual(hr.sent[-1], fp.stop_slots(fp.SLOT_F1))

    def test_effect_without_hidraw_reports_unavailable(self):
        self.fm.attach(FakeEvdev(), None)
        with self.assertRaises(ForceError) as ctx:
            self.fm.effect("damper", 0.25)
        self.assertIn("EINVAL", str(ctx.exception))
        self.assertEqual(ctx.exception.hint, "udev")

    def test_effect_uses_evdev_when_supported(self):
        ev = FakeEvdev(ff_bits=(fp.FF_CONSTANT, fp.FF_SPRING, fp.FF_PERIODIC))
        self.fm.attach(ev, None)
        self.assertEqual(self.fm.effect("spring", 0.25)["backend"], "evdev")
        self.assertEqual(self.fm.effect("sine", 0.25)["backend"], "evdev")

    def test_stop_all(self):
        ev, hr = FakeEvdev(), FakeHidraw()
        self.fm.attach(ev, hr)
        self.fm.constant(0.2)
        self.fm.effect("friction", 0.2)
        res = self.fm.stop_all()
        self.assertTrue(res["ok"])
        self.assertTrue(res["raw_stop_sent"])
        self.assertEqual(hr.sent[-1], fp.stop_all())
        self.assertEqual(ev.uploaded, {})
        self.assertEqual(self.fm.active, {})

    def test_raw_blocking_clamping_watchdog(self):
        hr = FakeHidraw()
        self.fm.attach(None, hr)
        with self.assertRaises(ForceError):
            self.fm.raw(bytes([0x0A, 0x20, 0, 0, 0, 0, 0]))
        self.assertEqual(hr.sent, [])
        res = self.fm.raw(bytes([0x11, 0x08, 0xFF, 0x80, 0, 0, 0]))
        self.assertTrue(res["clamped"])
        self.assertTrue(res["watchdog"])
        self.assertEqual(hr.sent[-1][2], 0x80 + int(127 * 0.6))
        self.clock.t += 5.1
        self.assertEqual(self.fm.tick(), ["raw"])
        self.assertEqual(hr.sent[-1], fp.stop_slots(0xF))
        res = self.fm.raw(fp.set_leds(3))
        self.assertFalse(res["watchdog"])

    def test_autocenter_clamped_and_gain(self):
        ev = FakeEvdev()
        self.fm.attach(ev, None)
        res = self.fm.set_autocenter(100)
        self.assertEqual(res["autocenter"], 60)
        self.assertTrue(res["clamped"])
        self.assertEqual(ev.calls[-1], ("autocenter", int(60 * 0xFFFF / 100)))
        self.assertEqual(self.fm.set_gain(150)["gain"], 100)

    def test_readonly_evdev_cannot_force(self):
        self.fm.attach(FakeEvdev(writable=False), None)
        with self.assertRaises(ForceError):
            self.fm.constant(0.2)
        with self.assertRaises(ForceError):
            self.fm.set_gain(50)

    def test_detach_drops_evdev_effects(self):
        ev = FakeEvdev()
        self.fm.attach(ev, None)
        self.fm.constant(0.2)
        self.fm.detach_evdev()
        self.assertEqual(self.fm.active, {})


if __name__ == "__main__":
    unittest.main()
