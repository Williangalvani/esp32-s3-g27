# G27 ESP32-S3 main board

Firmware for an **ESP32-S3 board that replaces the main board of a Logitech G27 racing wheel**.

The board **pretends to be the original**. Over native USB (TinyUSB) it enumerates as a
**Logitech G27 Racing Wheel, `046d:c29b`**, follows the **Logitech force feedback protocol**, and
tries to behave the same way. Games, Logitech Profiler and the Linux `hid-lg4ff` driver treat it as a
real G27. The original mechanics stay: motors, optical encoder, wheel-rim buttons and RPM LEDs, pedals
and H-pattern shifter.

## What works

* **Wheel:** quadrature optical encoder (PCNT hardware counter), 14-bit axis, automatic **homing** to
  both end stops at power-up, wheel range 40–900° (**default 900°**).
* **Force feedback:** the Logitech classic FFB protocol (`images/protocol.pdf`, V1.5). All 15 force
  types, 4 slots, default spring/autocenter, watchdog, a 2 ms FFB loop, 20 kHz H-bridge PWM.
* **Extended commands:** wheel range (`0x02`, `0x03`, `0x81`), RPM LEDs (`0x12`), identity / mode
  switching (`0x01`, `0x09`, `0x0a`, `0x10`, `0x11`).
* **Pedals:** throttle, brake and clutch on ADC1, calibrated, 255 = released and 0 = fully pressed.
* **Shifter:** H-pattern gears 1–6 + R (push-down), D-pad, 4 black and 4 red buttons.
* **Wheel rim:** 2 paddles + 6 buttons (74HC165), 10 RPM LEDs (74HC595).

## Architecture at a glance

```
             native USB (TinyUSB HID, 046d:c29b)
  Host  ◄──────────────────────────────────────────►  ESP32-S3 (FreeRTOS, 1 kHz tick)
                                                         │
     TinyUSB task ── FFB / extended commands ──► FfbController ◄── wheel_mon (2 ms FFB loop) ──► H-bridge PWM
     usb_mode     ── identity switch, USB-reset → FFB reset                    ▲
     g27_task     ── 2 ms: ADC pedals+shifter, gears, buttons ──► 11-byte HID report
     wheel_home   ── power-up homing (one-shot) ──► starts wheel_mon            │
     led_task     ── RPM LEDs (74HC595)                                 encoder (PCNT)
     btn_task_8 / btn_task_41 ── rim / shifter buttons (74HC165), 20 ms
```

[docs/architecture.md](docs/architecture.md) has the task table, the module diagram and the HID report
layout.

## Pinout summary

| GPIO | Function | GPIO | Function |
| ---: | --- | ---: | --- |
| 4 | Throttle (ADC1 ch3) | 13 | Encoder A, **via diode** + internal pull-up |
| 5 | Brake (ADC1 ch4) | 14 | Encoder B, **via diode** + internal pull-up |
| 6 | Clutch (ADC1 ch5) | 15 | Rim buttons 74HC165 Q7 |
| 8 | Rim buttons 74HC165 PL | 16 | RPM LEDs 74HC595 data |
| 9 | Shifter X (ADC1 ch8) | 17 | Shared shift clock (595 + rim 165) |
| 10 | Shifter Y (ADC1 ch9) ⚠ also CLK_INH | 18 | RPM LEDs 74HC595 latch |
| 11 | MOT_A PWM (left) | 39 / 40 / 41 | Shifter 165: CLK / Q7 / PL |
| 12 | MOT_B PWM (right) | 19 / 20 | Native USB D− / D+ |

> ⚠️ **ESP32-S3 pins are not 5 V tolerant.** The 5 V optical encoder must be connected through **one
> series diode per line, cathode (stripe) towards the encoder**, with the ESP32-S3's internal 3.3 V
> pull-ups. A direct connection injects current into ADC1 and corrupts the pedals; a resistor divider
> loads the encoder's weak pull-up below V_IH. Feed the pedal pots and the rim shift registers from
> 3.3 V.

Full pin table, wiring diagrams (encoder diodes, pedal DB9, shifter zones, H-bridge, shift registers)
and the GPIO10 note: **[docs/hardware.md](docs/hardware.md)**.

## Quick start

```sh
pio run                 # build
pio run -t upload       # flash via the dev board's USB-UART bridge (upload_port in platformio.ini)
pio device monitor      # logs, 115200 baud
```

Then **unplug the UART cable and use only the native USB cable.** With both plugged in, the board
can boot into ROM download mode and show up as `303a:1001` (see
[troubleshooting](docs/troubleshooting.md)).

> ⚠️ Every power-up or reset runs **homing**: the motor drives the wheel to both end stops and back to
> the centre. Keep hands off the rim while it boots.

* **Linux:** install the udev rule for non-root `/dev/hidraw*`, `range` and RPM LED access, see
  [docs/usage.md](docs/usage.md#linux).
* **Windows:** set **Degrees of Rotation = 900** in Logitech Profiler. It may set 200°, which makes
  the steering extremely sensitive.
* **Dashboard:** `cd runtime-ui && ./run.sh` serves live telemetry, configuration, FFB tests and a
  guarded "Reset ESP32" button at <http://localhost:8727>, see [runtime-ui/README.md](runtime-ui/README.md)
  and [docs/usage.md](docs/usage.md#companion-dashboard-runtime-ui).

## Documentation

| Document | Content |
| --- | --- |
| [docs/architecture.md](docs/architecture.md) | Boot sequence, FreeRTOS tasks, module relationships, USB identity, HID report and button map |
| [docs/hardware.md](docs/hardware.md) | GPIO map, encoder diode level-shifter, motor H-bridge, rim shift registers, pedals + calibration, shifter gear zones, GPIO10 conflict |
| [docs/ffb-protocol.md](docs/ffb-protocol.md) | Supported FFB commands and force types, extended commands, wheel range, RPM LEDs, mode switching, safety, homing |
| [docs/usage.md](docs/usage.md) | Build/flash, Linux (`hid-lg4ff`, udev rule), companion UI, Windows, VM passthrough scripts |
| [runtime-ui/README.md](runtime-ui/README.md) | Web dashboard: requirements, `run.sh` options, telemetry sources, FFB safety, Reset ESP32, udev, REST/WebSocket API, tests |
| [docs/troubleshooting.md](docs/troubleshooting.md) | `303a:1001` / ROM download mode, 200° range, pedal noise, homing failures, gears, permissions |

## Repository layout

```
src/            firmware sources (main.cpp, wheel_controller, ffbController, buttons, leds, shared_pins)
include/        headers (pin definitions live here and in src/main.cpp)
images/         protocol.pdf (Logitech FFB protocol V1.5), 74HC165/74HC595 datasheets,
                rim-board photos, pedal DB9 wiring, annotated GIMP files
utils/          scripts to pass the wheel through to a libvirt "win10" VM
runtime-ui/     companion web dashboard (Python 3 + aiohttp backend, static JS frontend, unit tests)
docs/           this documentation
```

The repo name (`…-tinyusb-sdmmc`) and `src/Kconfig.projbuild` are left over from the ESP-IDF TinyUSB
MSC/SD-card example the project started from. The firmware does not use the SD card or MSC.

## Known limitations

* Compatibility modes (DF-EX, DFP, G25, DFGT) change only the USB PID. Reports keep the G27 layout.
* Raw mode (CMD `0x0b`) and dead band (CMD `0x0f`) are ignored. HID++ FFB is not implemented.
* The 144-byte HID feature report stalls (larger than the 64-byte endpoint buffer).
* GPIO10 is assigned both to shifter Y and to the rim 74HC165 CLK_INH. Left unchanged on purpose until
  the schematic is checked ([details](docs/hardware.md#8-the-gpio10-conflict-shifter-y-vs-clk_inh)).
* The wheel range is not persisted and starts at 900° on every power-up.
