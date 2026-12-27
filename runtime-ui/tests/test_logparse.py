import os
import unittest

from g27ui.logparse import Telemetry, parse_line
from g27ui.uart import LineSplitter

SHIFTER = ("I (20921) g27_wheel: Shifter: X=239, Y=-2, Down=0 | Neutral=0 | Gears: 1=0, 2=0, "
           "3=0, 4=0, 5=0, 6=0, R=0, Buttons: 0")


class ParseLineTests(unittest.TestCase):
    def test_shifter(self):
        ev = parse_line(SHIFTER)
        self.assertEqual(ev["type"], "shifter")
        self.assertEqual((ev["x"], ev["y"], ev["down"], ev["neutral"]), (239, -2, 0, 0))
        self.assertEqual(ev["gear"], "N")
        self.assertEqual(ev["ts"], 20921)
        self.assertFalse(ev["garbled"])

    def test_shifter_gear_and_reverse(self):
        ev = parse_line("I (5) g27_wheel: Shifter: X=-700, Y=800, Down=1 | Neutral=0 | Gears: 1=0, "
                        "2=0, 3=0, 4=0, 5=0, 6=0, R=1, Buttons: 16384")
        self.assertEqual(ev["gear"], "R")
        self.assertEqual(ev["buttons"], 16384)
        ev = parse_line("I (5) g27_wheel: Shifter: X=700, Y=-800, Down=0 | Neutral=0 | Gears: 1=1, "
                        "2=0, 3=0, 4=0, 5=0, 6=0, R=0, Buttons: 0")
        self.assertEqual(ev["gear"], "1")

    def test_button_controller(self):
        ev = parse_line("I (21611) BTN_CTRL: Button controller (PL:8) state: 0x00a1")
        self.assertEqual((ev["type"], ev["pl"], ev["state"]), ("buttons", 8, 0xA1))

    def test_wheel_ctrl_events(self):
        self.assertEqual(parse_line("W (949) wheel_ctrl: Wheel controller not initialized")["type"],
                         "wheel_status")
        ev = parse_line("I (5000) wheel_ctrl: Wheel range set to 540 degrees (normalized: 0.60)")
        self.assertEqual((ev["type"], ev["degrees"], ev["normalized"]), ("wheel_range", 540, 0.6))
        ev = parse_line("I (9000) wheel_ctrl: Homing complete: left=-1200, right=1180, center=-10, range=1190")
        self.assertEqual((ev["stage"], ev["left"], ev["right"], ev["center"], ev["range"]),
                         ("complete", -1200, 1180, -10, 1190))
        self.assertEqual(parse_line("I (449) wheel_ctrl: Moving to left limit")["stage"], "moving_left")
        self.assertEqual(parse_line("I (1) wheel_ctrl: Right limit found at position: 1180")["right"], 1180)
        self.assertEqual(parse_line("I (1) wheel_ctrl: Reached center position: 3")["position"], 3)
        self.assertEqual(parse_line("I (439) wheel_ctrl: Starting homing procedure")["stage"], "start")

    def test_ffb_commands(self):
        self.assertEqual(parse_line("I (1) g27_wheel: PLAY_FORCE: 1")["mask"], 1)
        ev = parse_line("I (1) g27_wheel: STOP_FORCE: 15")
        self.assertEqual((ev["cmd"], ev["mask"]), ("STOP_FORCE", 15))
        self.assertEqual(parse_line("I (1) g27_wheel: WHEEL_RANGE_CHANGE")["cmd"], "WHEEL_RANGE_CHANGE")
        self.assertEqual(parse_line("I (1) g27_wheel: CHANGE_WHEEL_RANGE_TO_200_DEGREES")["cmd"],
                         "CHANGE_WHEEL_RANGE_TO_200_DEGREES")
        self.assertEqual(parse_line("I (1) g27_wheel: SET_DEFAULT_SPRING: 13 4 4")["args"], [13, 4, 4])
        self.assertEqual(parse_line("I (1) g27_wheel: DEFAULT_SPRING_OFF")["type"], "ffb_cmd")
        ev = parse_line("I (1) ffb: Force 2: Spring force")
        self.assertEqual((ev["type"], ev["slot"], ev["force"]), ("force_eval", 2, "Spring"))
        ev = parse_line(">force_current:-0.250000")
        self.assertEqual((ev["type"], ev["value"]), ("force_current", -0.25))

    def test_reset_and_boot(self):
        ev = parse_line("rst:0x1 (POWERON),boot:0x2b (SPI_FAST_FLASH_BOOT)")
        self.assertEqual((ev["type"], ev["reason"]), ("reset", "POWERON"))
        self.assertEqual(parse_line("ESP-ROM:esp32s3-20210327")["type"], "boot")

    def test_garbled_interleaved_lines(self):
        # Real garbled samples captured from the UART.
        ev = parse_line("I (578959) g27_wheel: Shifter: X=220, Y=(PL:8) state: 0x0000")
        self.assertEqual(ev["type"], "garbled")
        ev = parse_line("I (42921) g27_wheel: Shifter: X=211, Y=-25, Down=0 | Neutral=0 | Gears: 1=0, "
                        "2=0, 3=0, 4=0, 5=0, 6=0, R=0, Butto0, 4=0, 5=0, 6=0, R=0, Buttons: 0")
        self.assertEqual(ev["type"], "garbled")
        for junk in ("l=0 | Gears: 1=0, 2=0, 3=ral=0 | Gears: 1=0, 2=0, 3=0",
                     " (613649) BTN_CTRL: Button controller 00", "(PL:8) state: 0x0000",
                     "", "\ufffd\ufffd", "I (12) : nothing", "W (abc) wheel_ctrl: x"):
            ev = parse_line(junk)
            self.assertIn(ev["type"], ("raw", "garbled"), junk)
        # junk glued in front of a complete message: still parsed, flagged garbled
        ev = parse_line("0, 4=0, 5=0I (21611) BTN_CTRL: Button controller (PL:8) state: 0x0003")
        self.assertEqual((ev["type"], ev["state"], ev["garbled"]), ("buttons", 3, True))
        # two headers: the last complete one wins
        ev = parse_line("I (1) BTN_CTRL: ButtI (2) BTN_CTRL: Button controller (PL:41) state: 0x4000")
        self.assertEqual((ev["pl"], ev["state"], ev["ts"]), (41, 0x4000, 2))

    def test_never_raises_on_random_bytes(self):
        import random
        rnd = random.Random(1)
        for _ in range(500):
            s = "".join(chr(rnd.randint(0, 0x2FF)) for _ in range(rnd.randint(0, 120)))
            parse_line(s)
            parse_line(SHIFTER[: rnd.randint(0, len(SHIFTER))] + s)


class TelemetryTests(unittest.TestCase):
    def test_aggregation(self):
        t = Telemetry()
        t.feed(SHIFTER, now=100.0)
        t.feed("I (21611) BTN_CTRL: Button controller (PL:8) state: 0x0002", now=100.1)
        t.feed("I (21700) g27_wheel: STOP_FORCE: 15", now=100.2)
        t.feed("I (21800) wheel_ctrl: Wheel range set to 900 degrees (normalized: 1.00)", now=100.3)
        t.feed("garbage", now=100.4)
        snap = t.snapshot()
        self.assertEqual(snap["shifter"]["x"], 239)
        self.assertEqual(snap["button_ctrl"]["8"]["state"], 2)
        self.assertEqual(snap["ffb_counts"], {"STOP_FORCE": 1})
        self.assertEqual(snap["wheel_range"]["degrees"], 900)
        self.assertEqual(snap["uptime_ms"], 21800)
        self.assertEqual(snap["stats"]["unparsed"], 1)
        self.assertEqual(len(t.lines_since(3)), 2)
        self.assertEqual(snap["resets"], [])

    def test_reset_detection(self):
        t = Telemetry()
        t.feed("I (600000) BTN_CTRL: Button controller (PL:8) state: 0x0000", now=1)
        t.feed("rst:0x1 (POWERON),boot:0x2b (SPI_FAST_FLASH_BOOT)", now=2)
        self.assertEqual(t.snapshot()["resets"][0]["reason"], "POWERON")
        t2 = Telemetry()
        t2.feed("I (600000) BTN_CTRL: Button controller (PL:8) state: 0x0000", now=1)
        t2.feed("I (27) boot: ESP-IDF 5.3.2 2nd stage bootloader", now=2)
        self.assertEqual(t2.snapshot()["resets"][0]["reason"], "uptime_regressed")

    def test_garbled_timestamps_do_not_fake_reset(self):
        t = Telemetry()
        t.feed("I (600000) BTN_CTRL: Button controller (PL:8) state: 0x0000", now=1)
        t.feed("xxI (20) BTN_CTRL: Button controller (PL:8) state: 0x0000", now=2)
        self.assertEqual(t.snapshot()["resets"], [])

    def test_ring_buffer_bounded(self):
        t = Telemetry(ring_size=10)
        for i in range(50):
            t.feed(f"I ({i}) BTN_CTRL: Button controller (PL:8) state: 0x0000")
        self.assertEqual(len(t.lines), 10)
        self.assertEqual(t.lines[-1]["seq"], 50)

    @unittest.skipUnless(os.path.exists("/tmp/g27diag/boot2.txt"), "sample log not present")
    def test_real_boot_capture(self):
        t = Telemetry()
        sp = LineSplitter()
        with open("/tmp/g27diag/boot2.txt", "rb") as fh:
            for line in sp.feed(fh.read()):
                t.feed(line)
        snap = t.snapshot()
        self.assertTrue(any(r["reason"] == "POWERON" for r in snap["resets"]))
        self.assertGreater(snap["wheel_not_initialized"], 5)
        self.assertGreater(snap["stats"]["parsed"], 50)


class LineSplitterTests(unittest.TestCase):
    def test_split_partial_and_ansi(self):
        sp = LineSplitter()
        self.assertEqual(sp.feed(b"I (1) a: b"), [])
        self.assertEqual(sp.feed(b"c\r\n\x1b[0;32mI (2) x: y\x1b[0m\n"), ["I (1) a: bc", "I (2) x: y"])
        self.assertEqual(sp.feed(b"\xff\xfe\n"), ["\ufffd\ufffd"])

    def test_overlong_line_flushed(self):
        sp = LineSplitter()
        out = sp.feed(b"x" * (LineSplitter.MAX_LINE + 10))
        self.assertEqual(len(out), 1)


if __name__ == "__main__":
    unittest.main()
