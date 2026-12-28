# Troubleshooting

Logs: UART0 at 115200 baud through the dev board's USB-UART bridge (`pio device monitor`, or the
companion UI's log panel). Useful tags: `g27_wheel` (main), `wheel_ctrl` (encoder/motor/homing),
`ffb`, `BTN_CTRL`, `LED_CTRL`, `SHARED_PINS`.

---

## The wheel shows up as `303a:1001` instead of `046d:c29b`

**Symptom:** `lsusb` shows an Espressif **USB JTAG/serial debug unit, `303a:1001`**, on the native USB
port, and no Logitech G27. The firmware is not running.

**Cause:** the ESP32-S3 booted into **ROM download mode**. In that mode the native USB PHY keeps its
default USB-Serial-JTAG identity, `303a:1001`, and TinyUSB never starts. This happens when **both** the
USB-UART bridge cable (CH343, `1a86:55d3`) **and** the native USB cable are plugged in at power-up:

* The dev board's auto-flash circuit connects the CH343's **DTR/RTS** lines to **EN** (reset) and
  **GPIO0** (boot strap).
* During power-on, and while the host's `cdc_acm` driver enumerates and configures the CH343, the
  DTR/RTS lines can briefly sit in a state that holds **GPIO0 low** while EN is released.
* GPIO0 low at reset selects ROM download mode instead of booting from flash.

| DTR | RTS | EN | GPIO0 | Result |
| :-: | :-: | --- | --- | --- |
| 0 | 1 | low | high | chip held in reset |
| 0 | 0 | high | high | normal boot from flash |
| 1 | 0 | high | **low** | **ROM download mode** (`303a:1001`) |

**Fix:**

* **Daily use: leave only the native USB cable plugged in.** Connect the UART cable only to flash or
  read logs, and unplug it afterwards.
* For a **clean reset** while the UART is connected, pulse **RTS with DTR = 0**: DTR=0/RTS=1 (EN low)
  for about 150 ms, then DTR=0/RTS=0. This is esptool's "hard reset" sequence, and the companion UI's
  **"⟲ Reset ESP32"** button sends exactly this. With DTR kept at 0, GPIO0 stays high and the chip
  boots the firmware.
* Alternatively, unplug everything and plug in only the native USB cable.

Any reset runs homing, so the wheel will move.

---

## Steering is extremely sensitive on Windows

**Symptom:** a small rotation gives full lock in game, and the wheel hits a soft "wall" after about a
quarter turn.

**Cause:** Logitech Profiler (or a game profile) set the wheel range to **200°** instead of **900°**.
The firmware applies the range as the real G27 does. The reported axis is scaled by `900 / range`, and
the FFB soft end stop sits at ±range/2 (±100° at 200°). See
[ffb-protocol.md](ffb-protocol.md#wheel-range).

**Fix:** in **Logitech Profiler**, set **Degrees of Rotation = 900**, both globally and in any
per-game profile that overrides it. On Linux, check `/sys/bus/hid/devices/0003:046D:C29B.*/range`.
The firmware itself always starts at 900°.

---

## Pedals are noisy, jump, or lock at 0xFF depending on the wheel angle

**Cause:** the 5 V optical encoder outputs are wired **directly** to GPIO13/GPIO14. The ESP32-S3's ESD
clamp diodes conduct, and the injected current disturbs **ADC1**: throttle on GPIO4, brake on GPIO5.
The effect depends on which encoder lines are high, which is why it follows the wheel angle.

**Fix:** fit the **series diode level-shifter**: one diode per encoder line, **cathode (stripe) towards
the encoder**, anode towards GPIO13/GPIO14, relying on the internal pull-ups. See
[hardware.md §2](hardware.md#2-optical-encoder-diode-level-shifter-gpio13--gpio14).

Also check that the pedal pots are fed from 3.3 V, not 5 V
([hardware.md §5](hardware.md#5-pedals-db9)).

---

## Encoder does not count / homing fails

| Log message (`wheel_ctrl`) | Likely cause |
| --- | --- |
| `Homing failed: travel too small (N counts)` | The encoder did not count while the motor ran, or the motor did not move. Check: diode orientation (cathode towards the encoder); that the internal pull-ups are enabled (commit `d0fa460`, needed with the diodes); encoder supply and ground; H-bridge supply and the `MOT_A`/`MOT_B` wiring |
| `Homing: left/right limit not found within 15000 ms` | The encoder kept changing for 15 s, so no end stop was detected. Suspect noise or glitches on ENC_A/ENC_B |
| `Centering timed out at position …` | `move_to_center()` did not settle within 5 s. This is not fatal: FFB still starts. The stiction floor `kMinPower = 0.25` and `kMaxPower = 0.75` set how hard it pushes |
| `Homing failed, force feedback stays disabled` | Follows either failure above. The wheel axis stays at centre (0x2000) and no force is applied until the next reset |

A resistor-divider level shifter also makes the encoder fail: the high level is only about 1.3 V, below
V_IH. Use the diodes.

---

## No force feedback

1. **Did homing succeed?** Until it does, `move()` ignores all forces and the axis reads centre.
2. **USB bus reset / reconnect:** the firmware clears every effect (`ffb_controller.reset()`). The game
   or driver must download them again. This is normal.
3. **Watchdog:** if the host set a watchdog with CMD `0x0a`, forces stop after N × 2 ms without an
   output report.
4. **Default spring is off at power-up.** Autocenter only works after the host enables it.
5. **Linux:** `hid-lg4ff` only exposes `FF_CONSTANT`, `FF_GAIN` and `FF_AUTOCENTER` through evdev. Other
   effects need raw packets on `/dev/hidraw*`, which requires the udev rule
   ([usage.md](usage.md#udev-rule-non-root-access-to-hidraw-sysfs-and-leds)).

---

## The wheel moves on its own when I plug it in, flash, or open a serial monitor

This is expected. Every boot runs **homing**: full power to the left stop, then the right stop, then
back to the centre. A UART monitor or tool that toggles DTR/RTS resets the chip, and so does flashing.
The companion UI opens the UART read-only, without touching DTR/RTS (no `HUPCL`).

---

## Wrong or false gears (especially 4th)

* Gears use calibrated 12-bit ADC bounding boxes (`SHIFTER_ODD_X_MIN=3600`, `SHIFTER_EVEN_X_MAX=1360`,
  columns `<=1760`, `2080…3040`, `>=3360`) with unmapped neutral dead-gaps in between. See
  [hardware.md §6](hardware.md#6-h-pattern-shifter).
* Check your shifter's real pot ranges from the HID report: bytes 8/9 carry `adc >> 4` (0…255). The
  firmware's `Shifter: X=… Y=…` debug log is compiled out at the current log level
  (`CONFIG_LOG_MAXIMUM_LEVEL=3`).
* Shifter Y is on GPIO10, which is also configured as the wheel buttons' CLK_INH. See
  [hardware.md §8](hardware.md#8-the-gpio10-conflict-shifter-y-vs-clk_inh).

---

## Permission denied on `/dev/hidraw*`, `range` or the LED `brightness` files

Install the udev rule ([usage.md](usage.md#udev-rule-non-root-access-to-hidraw-sysfs-and-leds)) and
keep the **`70-`** prefix. `TAG+="uaccess"` must run before `73-seat-late.rules`. Apply it with
`udevadm trigger` instead of replugging.

---

## RPM LEDs or rim buttons do not work

* LED and rim-button traffic share the shift clock (GPIO17). Watch for
  `Failed to acquire shift clock semaphore` warnings.
* Check that the rim board's Vcc (rim connector pin 1) is powered at 3.3 V and that its 7-pin connector
  is wired as in [hardware.md §4](hardware.md#4-wheel-rim-board-buttons-74hc165-and-rpm-leds-74hc595).
* LEDs stay off until the host sends EXT_CMD `0x12` (or CMD `0x09`). On Linux, write
  `/sys/class/leds/*::RPM*/brightness` (needs the udev rule).

---

## Software that queries HID feature reports fails

The report descriptor declares a 144-byte feature report, as the real G27 does. It is larger than the
TinyUSB HID endpoint buffer (64 bytes), so feature `GET/SET_REPORT` requests stall. This is a known
limitation.
