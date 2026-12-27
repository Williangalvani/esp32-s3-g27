import struct
import unittest

from g27ui import ffpackets as fp


class BuilderTests(unittest.TestCase):
    def test_all_packets_are_7_bytes(self):
        pkts = [fp.stop_all(), fp.stop_slots(1), fp.default_spring_off(), fp.set_range(540),
                fp.set_leds(0x1F), fp.constant(0.2), fp.spring(0.25), fp.damper(0.25),
                fp.friction(0.2), fp.triangle(0.2), fp.square(0.2), *fp.autocenter(0x4000)]
        for p in pkts:
            self.assertEqual(len(p), 7, fp.hexstr(p))

    def test_range(self):
        self.assertEqual(fp.set_range(900), bytes([0xF8, 0x81, 0x84, 0x03, 0, 0, 0]))
        self.assertEqual(fp.set_range(200), bytes([0xF8, 0x81, 0xC8, 0x00, 0, 0, 0]))
        self.assertEqual(fp.set_range(5), fp.set_range(40))      # clipped
        self.assertEqual(fp.set_range(5000), fp.set_range(900))

    def test_leds(self):
        self.assertEqual(fp.set_leds(0xFF), bytes([0xF8, 0x12, 0x1F, 0, 0, 0, 0]))

    def test_stop(self):
        self.assertEqual(fp.stop_all(), bytes([0xF3, 0, 0, 0, 0, 0, 0]))
        self.assertEqual(fp.stop_slots(fp.SLOT_F0), bytes([0x13, 0, 0, 0, 0, 0, 0]))

    def test_constant_matches_hid_lg4ff_layout(self):
        p = fp.constant(0.25, max_force=1.0)
        self.assertEqual(p[0], 0x11)
        self.assertEqual(p[1], 0x08)
        self.assertEqual(p[2], 0x80 + round(0.25 * 127))
        self.assertEqual(p[3], 0x80)
        self.assertEqual(fp.constant(0.0), fp.stop_slots(fp.SLOT_F0))

    def test_autocenter_like_kernel(self):
        self.assertEqual(fp.autocenter(0), [fp.default_spring_off()])
        a, b = fp.autocenter(0xFFFF)
        self.assertEqual(a[:2], bytes([0xFE, 0x0D]))
        self.assertEqual(b, bytes([0x14, 0, 0, 0, 0, 0, 0]))
        # kernel math for full scale: expand_a = (0x0c*0xaaaa + 6*(0x5555)) >> 1
        ea = ((0x0C * 0xAAAA) + 0x06 * (0xFFFF - 0xAAAA)) >> 1
        eb = (0x80 * 0xAAAA) + 0xFF * (0xFFFF - 0xAAAA)
        self.assertEqual((a[2], a[3], a[4]), (ea // 0xAAAA, ea // 0xAAAA, eb // 0xAAAA))

    def test_spring_layouts(self):
        p = fp.spring(0.6, deadband=2, max_force=1.0)
        self.assertEqual(p[0], (fp.SLOT_F1 << 4) | 0x01)
        self.assertEqual(p[1], fp.FT_HIRES_SPRING)
        self.assertEqual((p[2], p[3]), (125, 130))
        self.assertEqual(p[4], (9 << 4) | 9)
        self.assertEqual(p[6], 153)
        c = fp.spring(1.0, hires=False, max_force=1.0)
        self.assertEqual((c[1], c[4]), (fp.FT_SPRING, 0x77))

    def test_damper_friction_triangle(self):
        d = fp.damper(1.0, max_force=1.0)
        self.assertEqual((d[0], d[1], d[2], d[4]), (0x41, fp.FT_HIRES_DAMPER, 15, 15))
        f = fp.friction(0.2)
        self.assertEqual((f[0], f[1]), (0x81, fp.FT_FRICTION))
        t = fp.triangle(0.2, step=4, loops_per_step=1)
        self.assertEqual((t[1], t[4], t[5], t[6]), (fp.FT_TRAPEZOID, 0, 0, 0x14))
        self.assertGreater(t[2], 0x80)
        self.assertLess(t[3], 0x80)

    def test_parse_hex(self):
        want = bytes([0x11, 0x08, 0x80, 0x80, 0, 0, 0])
        self.assertEqual(fp.parse_hex("11 08 80 80 00 00 00"), want)
        self.assertEqual(fp.parse_hex("0x11,0x08,0x80,0x80,0,0,0"), want)
        self.assertEqual(fp.parse_hex("11088080000000"), want)
        for bad in ("11 08", "zz 00 00 00 00 00 00", "100 0 0 0 0 0 0", "11 08 80 80 00 00 00 00"):
            with self.assertRaises(ValueError):
                fp.parse_hex(bad)


class SafetyClampTests(unittest.TestCase):
    def test_clamp_fraction(self):
        self.assertEqual(fp.clamp_fraction(2.0, 0.6), 0.6)
        self.assertEqual(fp.clamp_fraction(-2.0, 0.6), -0.6)
        self.assertEqual(fp.clamp_fraction(0.1, 0.6), 0.1)
        self.assertEqual(fp.clamp_fraction(0.5, 7.0), 0.5)   # max_force itself capped to 1
        self.assertEqual(fp.clamp_strength(-1, 0.6), 0.0)
        self.assertEqual(fp.clamp_strength(5, 0.3), 0.3)

    def test_nan_is_safe(self):
        self.assertEqual(fp.clamp_fraction(float("nan"), 0.6), 0)
        self.assertEqual(fp.clamp_strength(float("nan"), 0.6), 0)
        self.assertEqual(fp.level_byte(float("nan")), 0x80)
        self.assertEqual(fp.clamp_fraction(float("inf"), 0.6), 0.6)

    def test_level_byte_capped(self):
        self.assertEqual(fp.level_byte(1.0, 0.5), 0x80 + round(0.5 * 127))
        self.assertEqual(fp.level_byte(-1.0, 0.5), 0x80 - round(0.5 * 127))
        self.assertEqual(fp.constant(1.0, 0.5)[2], fp.constant(0.9, 0.5)[2])

    def test_builders_respect_cap(self):
        self.assertLessEqual(fp.spring(1.0, max_force=0.3)[6], round(0.3 * 255))
        self.assertLessEqual(fp.friction(1.0, max_force=0.3)[4], round(0.3 * 255))
        t = fp.triangle(1.0, max_force=0.3)
        self.assertLessEqual(t[2], 0x80 + round(0.3 * 127))
        self.assertGreaterEqual(t[3], 0x80 - round(0.3 * 127))

    def test_inspect_raw_clamps_constant(self):
        res = fp.inspect_raw(bytes([0x11, 0x08, 0xFF, 0x00, 0, 0, 0]), 0.5)
        self.assertTrue(res["clamped"])
        self.assertTrue(res["is_force"])
        self.assertEqual(res["packet"][2], 0x80 + 63)
        self.assertEqual(res["packet"][3], 0x80 - 63)
        res = fp.inspect_raw(bytes([0xF1, 0x00, 0x00, 0xFF, 0x80, 0x80, 0]), 0.5)
        self.assertEqual(res["packet"][2:6], bytes([0x80 - 63, 0x80 + 63, 0x80, 0x80]))

    def test_inspect_raw_blocks_dangerous(self):
        self.assertIsNotNone(fp.inspect_raw(bytes([0x0A, 0x10, 0, 0, 0, 0, 0]))["blocked"])  # watchdog
        self.assertIsNone(fp.inspect_raw(bytes([0x0A, 0x00, 0, 0, 0, 0, 0]))["blocked"])     # watchdog off
        self.assertIsNotNone(fp.inspect_raw(bytes([0xF8, 0x10, 0, 0, 0, 0, 0]))["blocked"])  # USB detach
        self.assertIsNotNone(fp.inspect_raw(bytes([0xF8, 0x09, 4, 1, 0, 0, 0]))["blocked"])
        self.assertIsNotNone(fp.inspect_raw(bytes([0x0B, 0, 0, 0, 0, 0, 0]))["blocked"])     # raw mode
        ok = fp.inspect_raw(fp.set_range(900))
        self.assertIsNone(ok["blocked"])
        self.assertFalse(ok["is_force"])
        self.assertFalse(fp.inspect_raw(fp.stop_all())["is_force"])

    def test_inspect_raw_spring_clip(self):
        res = fp.inspect_raw(bytes([0x21, 0x0B, 0x7D, 0x82, 0xFF, 0, 0xFF]), 0.4)
        self.assertEqual(res["packet"][6], round(0.4 * 255))


class StructTests(unittest.TestCase):
    def test_ff_effect_size_and_ioctls(self):
        if fp.PTR == 8:
            self.assertEqual(fp.FF_EFFECT_SIZE, 48)
            self.assertEqual(fp.EVIOCSFF, 0x40304580)
        self.assertEqual(fp.EVIOCRMFF, 0x40044581)
        self.assertEqual(fp.EVIOCGEFFECTS, 0x80044584)
        self.assertEqual(fp.EVIOCGABS(0), 0x80184540)

    def test_constant_effect_pack(self):
        e = fp.constant_effect(0.5, 3000, max_force=1.0)
        self.assertEqual(len(e), fp.FF_EFFECT_SIZE)
        etype, eid, direction = struct.unpack_from("<HhH", e)
        self.assertEqual((etype, eid, direction), (fp.FF_CONSTANT, -1, 0x4000))
        length, delay = struct.unpack_from("<HH", e, 10)
        self.assertEqual((length, delay), (3000, 0))
        level = struct.unpack_from("<h", e, fp._UNION_OFF)[0]
        self.assertEqual(level, round(0.5 * 0x7FFF))
        # clamped by max_force
        e = fp.constant_effect(-1.0, 1000, max_force=0.25)
        self.assertEqual(struct.unpack_from("<h", e, fp._UNION_OFF)[0], -round(0.25 * 0x7FFF))

    def test_condition_and_periodic_pack(self):
        e = fp.condition_effect(fp.FF_SPRING, 0.25, 2000, max_force=1.0)
        self.assertEqual(len(e), fp.FF_EFFECT_SIZE)
        rs, ls, rc, lc, db, c = struct.unpack_from("<HHhhHh", e, fp._UNION_OFF)
        self.assertEqual((rs, rc), (round(0.25 * 0xFFFF), round(0.25 * 0x7FFF)))
        p = fp.periodic_effect(0.2, 100, 1000, max_force=1.0)
        self.assertEqual(len(p), fp.FF_EFFECT_SIZE)
        wf, period, mag = struct.unpack_from("<HHh", p, fp._UNION_OFF)
        self.assertEqual((wf, period, mag), (fp.FF_SINE, 100, round(0.2 * 0x7FFF)))

    def test_input_event(self):
        ev = fp.input_event(fp.EV_FF, fp.FF_GAIN, 0xFFFF)
        self.assertEqual(len(ev), fp.INPUT_EVENT.size)
        self.assertEqual(fp.INPUT_EVENT.unpack(ev)[2:], (fp.EV_FF, fp.FF_GAIN, 0xFFFF))


if __name__ == "__main__":
    unittest.main()
