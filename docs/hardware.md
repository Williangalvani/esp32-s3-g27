# Hardware: pinout and wiring

This page describes how the ESP32-S3 connects to the G27 parts: the wheel encoder and motor, the wheel-rim
buttons and RPM LEDs, the pedals and the H-pattern shifter.

The pin numbers come from the source code. If this page and the code ever disagree, the code is right:

| What | Where it is defined |
| --- | --- |
| Motor and encoder pins, PWM settings | `include/wheel_controller.h` |
| Encoder pull-ups, PCNT setup, PWM setup | `src/wheel_controller.cpp` (`setup_encoder()`, `setup_motor()`) |
| Wheel and shifter button shift registers | `include/buttons.h` |
| RPM LED shift register | `include/leds.h` |
| Shared shift clock | `include/shared_pins.h`, `src/shared_pins.cpp` |
| Pedal and shifter ADC channels, calibration, gear zones | `src/main.cpp` |

Reference material in `images/`:

| File | Content |
| --- | --- |
| `images/f4k9WWs.png` | G27/G29/G920 pedal DB9 wiring |
| `images/20250308_011841.jpg`, `images/20250308_011914.jpg` | Wheel-rim board (Logitech "SNOWBALL WHEEL 210-001109 REV.001"), both sides |
| `images/g27.xcf` (GIMP) | The same rim-board photo, with the 7-pin connector signals annotated |
| `images/shifter.xcf` (GIMP) | Photo of the shifter PCB |
| `images/74HC_HCT165.pdf`, `images/MC74HC595A-D.PDF` | Shift register datasheets |
| `images/protocol.pdf` | Logitech Force Feedback Protocol V1.5 |

---

## 1. Complete GPIO map

| GPIO | Signal | Direction / peripheral | Defined as | Notes |
| ---: | --- | --- | --- | --- |
| 4 | Throttle (gas) pedal | ADC1 channel 3 | `PEDAL_THROTTLE_CHANNEL` (`main.cpp`) | Pedal DB9 pin 2 |
| 5 | Brake pedal | ADC1 channel 4 | `PEDAL_BRAKE_CHANNEL` | Pedal DB9 pin 3 |
| 6 | Clutch pedal | ADC1 channel 5 | `PEDAL_CLUTCH_CHANNEL` | Pedal DB9 pin 4 |
| 8 | Wheel buttons 74HC165 `PL` (parallel load) | output | `DEFAULT_BUTTONS_PL_PIN` (`buttons.h`) | Rim connector pin 2 |
| 9 | Shifter X position | ADC1 channel 8 | `SHIFTER_X_CHANNEL` | |
| 10 | **Shifter Y position** *and* **wheel 74HC165 `CLK_INH`** | ADC1 channel 9 / output | `SHIFTER_Y_CHANNEL` and `DEFAULT_BUTTONS_CLK_INH_PIN` | **Assigned twice.** See [section 8](#8-the-gpio10-conflict-shifter-y-vs-clk_inh) |
| 11 | `MOT_A`, H-bridge input A | LEDC PWM, channel 1, 20 kHz, 8 bit | `MOT_A` (`wheel_controller.h`) | PWM on this pin turns the wheel **left** |
| 12 | `MOT_B`, H-bridge input B | LEDC PWM, channel 0, 20 kHz, 8 bit | `MOT_B` | PWM on this pin turns the wheel **right** |
| 13 | `ENC_A`, encoder channel A | PCNT input, internal pull-up | `ENC_A` | **Connect through a diode**, see [section 2](#2-optical-encoder-diode-level-shifter-gpio13--gpio14) |
| 14 | `ENC_B`, encoder channel B | PCNT input, internal pull-up | `ENC_B` | **Connect through a diode** |
| 15 | Wheel buttons 74HC165 `Q7` (serial out) | input, pull-up | `DEFAULT_BUTTONS_Q7_PIN` | Rim connector pin 6 |
| 16 | RPM LEDs 74HC595 serial data (`A`) | output | `LED_DATA_PIN` (`leds.h`) | Rim connector pin 5 |
| 17 | Shared shift clock (74HC595 shift clock and wheel 74HC165 clock) | output | `SHARED_SHIFT_CLOCK_PIN` (`shared_pins.h`) | Rim connector pin 4. A FreeRTOS semaphore controls access |
| 18 | RPM LEDs 74HC595 latch clock | output | `LED_LATCH_CLOCK_PIN` | Rim connector pin 3 |
| 39 | Shifter buttons 74HC165 clock | output | `SHIFTER_BUTTONS_CLK_PIN` | The shifter chain has its own clock |
| 40 | Shifter buttons 74HC165 `Q7` | input, pull-up | `SHIFTER_BUTTONS_Q7_PIN` | |
| 41 | Shifter buttons 74HC165 `PL` | output | `SHIFTER_BUTTONS_PL_PIN` | |
| 19 / 20 | Native USB D− / D+ | USB OTG (TinyUSB) | fixed by the silicon | This is the G27 HID device |
| 43 / 44 | UART0 TX / RX | console, 115200 baud | `CONFIG_ESP_CONSOLE_UART_*` | Default ESP32-S3 UART0 pins. They go to the dev board's USB-UART bridge, which is used for logs and flashing |
| 0 / EN | Boot strap / reset | | dev board auto-reset circuit | Driven by the bridge's DTR/RTS lines. See [troubleshooting](troubleshooting.md) |

The **shifter push-down** ("stick pressed", needed for reverse) has no GPIO of its own. It is bit 14 of
the 16-bit word read from the shifter 74HC165 chain (see [section 6](#6-h-pattern-shifter)).

> ⚠️ **ESP32-S3 GPIOs are not 5 V tolerant.** The original G27 board runs the pedal potentiometers and the
> wheel-rim connector (which powers the 74HC165/74HC595) from 5 V. The firmware warns about this in
> `src/main.cpp` (review finding H6). Power the pots and the shift registers from 3.3 V, or divide their
> signals down. The 74HC family works at 3.3 V. The encoder needs the diode circuit below.

---

## 2. Optical encoder diode level-shifter (GPIO13 / GPIO14)

The G27's optical encoder uses **5 V logic**. Its outputs have only a weak internal pull-up. The
working connection to the ESP32-S3, which is fitted on the hardware, is **one series diode per encoder
line, plus the ESP32-S3's internal 3.3 V pull-ups**.

```
        G27 optical encoder                                     ESP32-S3
        (5 V logic, weak pull-up)                               (3.3 V)

                                                                  3V3
                                                                   │
                                                                  ┌┴┐ internal pull-up
                                            D1                    │ │ (GPIO_PULLUP_ONLY,
                                                                  └┬┘  setup_encoder())
        channel A output  o───────────────|<|──────────────────────┴──────o GPIO13  (ENC_A)
                                      cathode  anode
                                     (stripe)
                                            D2                    3V3
                                                                   │
                                                                  ┌┴┐ internal pull-up
                                                                  │ │
                                                                  └┬┘
        channel B output  o───────────────|<|──────────────────────┴──────o GPIO14  (ENC_B)
                                      cathode  anode
                                     (stripe)

        encoder GND       o───────────────────────────────────────────────o GND (common)
```

Short form:

```
G27 encoder A (5 V logic) ----|<|---- GPIO13 (ENC_A)   [internal pull-up to 3.3 V]
G27 encoder B (5 V logic) ----|<|---- GPIO14 (ENC_B)   [internal pull-up to 3.3 V]
                              ^
                              cathode (striped end) faces the encoder side
```

**Orientation:** the **cathode (striped end) goes towards the G27 encoder output**. The **anode goes
towards the ESP32-S3 GPIO**.

### How it works

| Encoder output | Diode | ESP32-S3 pin | Read as |
| --- | --- | --- | --- |
| **Low** (encoder pulls down) | forward-biased. The pull-up current flows from the GPIO through the diode into the encoder output | V_OL(encoder) + V_F(diode) | `0` |
| **High** (5 V) | reverse-biased: it blocks, so no current flows from the 5 V side into the ESP32-S3 | held at 3.3 V by the internal pull-up | `1` |

The 5 V side can never push current into the ESP32-S3 pin. The pull-ups are enabled in
`WheelController::setup_encoder()` (`src/wheel_controller.cpp`, commit `d0fa460`):

```cpp
// Enable internal 3.3 V pull-ups on encoder pins (needed for diode level-shifting)
ESP_ERROR_CHECK(gpio_set_pull_mode(static_cast<gpio_num_t>(ENC_A), GPIO_PULLUP_ONLY));
ESP_ERROR_CHECK(gpio_set_pull_mode(static_cast<gpio_num_t>(ENC_B), GPIO_PULLUP_ONLY));
```

**Firmware dependency:** these pull-ups are the only thing that pulls the pin high. Without them, the
pin floats whenever the diode blocks. Do not remove them while the diodes are fitted.

### Why not a direct connection or a resistor divider?

Two other approaches were tried on the bench and failed:

1. **Direct connection (5 V into the GPIO).** The 5 V encoder outputs inject current through the
   ESP32-S3's ESD clamp diodes. This disturbs **ADC1**: the throttle and brake readings (GPIO4 / GPIO5,
   ADC1 channels 3 / 4) got noisy and **locked up at 0xFF**. The fault depended on the **wheel angle**,
   because the angle decides which encoder lines are high at that moment. Pedal glitches that follow
   wheel position are the signature of this problem.
2. **Low-impedance resistor divider.** The divider loads the encoder's weak internal pull-up. The
   divided high level was only about **1.3 V**, below the ESP32-S3 input-high threshold V_IH
   (0.75 × VDD ≈ 2.5 V at 3.3 V), so the GPIO never saw a clean `1`.

The series diodes with internal pull-ups are reliable because they never load the encoder's high level
and never feed it to the ESP32-S3.

### Choosing the diodes

The repo does not record which diode part was fitted. The design constraint is:

* In the low state the pin sits at V_OL(encoder) + V_F(diode). This must stay below the ESP32-S3
  input-low threshold V_IL (0.25 × VDD ≈ 0.8 V). The current is small (only the internal pull-up's
  current), so a small-signal silicon diode usually meets this. A low-V_F Schottky gives more margin.
* The diode only needs to block 5 V − 3.3 V in reverse.

The quadrature decoding runs in hardware: PCNT unit, both edges of both channels, so ×4 resolution.
The count limits are −32768 … 32767 (`WHEEL_MIN_POS` / `WHEEL_MAX_POS`).

---

## 3. Motor H-bridge (GPIO11 / GPIO12)

```
   ESP32-S3                                  H-bridge                       G27 FFB motor(s)
                                             (part not documented
                                              in this repo)
   GPIO11  MOT_A ── LEDC ch1, 20 kHz, 8 bit ──► IN A          OUT A ─────┐
                                                                         (M)
   GPIO12  MOT_B ── LEDC ch0, 20 kHz, 8 bit ──► IN B          OUT B ─────┘

   GND ──────────────────────────────────────── GND ◄─── common ground with the motor supply
                                                VM  ◄─── motor supply (see note below)
```

* PWM: `PWM_FREQ` = 20 kHz, 8-bit duty (0–255), LEDC low-speed mode, timer 0 (`setup_motor()`).
* Drive scheme (`WheelController::drive()`): one input carries the PWM and the other is held at 0.
  * `MOT_A` = PWM, `MOT_B` = 0 → wheel turns **left**.
  * `MOT_B` = PWM, `MOT_A` = 0 → wheel turns **right**.
  * Both 0 → stop. Whether that brakes or coasts depends on the H-bridge.
* Force-to-PWM mapping: `pwm = 50 + |force| × 205`, where `kFrictionOffset = 50` overcomes static
  friction. If |force| < 0.01 (`kDeadBand`) the motor is stopped. `force` runs from −1.0 (left) to
  +1.0 (right).
* At boot the PWM is configured with duty 0 (motor off). The motor is driven only by homing and, after
  successful homing, by the FFB loop.

**Supply:** the firmware only produces the two logic-level PWM signals. The repo does not document the
H-bridge part or the motor supply voltage. Use the supply your H-bridge and the G27 motors are rated
for; the stock G27 motors run from the wheel's external DC adapter (check the adapter label for its
voltage). Keep the ESP32-S3 ground common with the H-bridge logic ground.

`set_force()` / `set_motor_power()` and the PID members of `WheelController` are older code. The
current FFB path does not use them; it only uses `drive()` via `move()`.

---

## 4. Wheel-rim board: buttons (74HC165) and RPM LEDs (74HC595)

The wheel rim keeps its original Logitech board (photos in `images/`). It carries one **74HC165**
(parallel-in/serial-out, for the 8 rim buttons and paddles) and one **HC595AG** (serial-in/parallel-out,
for the 10 RPM LEDs LD1…LD10). It connects to the main board through a **7-pin connector**.

The pinout below combines `include/leds.h`, the annotations in `images/g27.xcf`, and the GPIO
assignments in the code. The annotated photo lists the pins left to right as
GND, Q7, A, Sc, Lc, PL, Vcc. The table uses the numbering from `leds.h`.

| Rim pin (`leds.h`) | Photo label | Goes to (rim board) | ESP32-S3 | Direction |
| :-: | --- | --- | --- | --- |
| 1 | Vcc | 74HC165 / 74HC595 supply | **3.3 V** (see warning) | power |
| 2 | PL | 74HC165 pin 1 (`PL`, parallel load, active low) | GPIO8 | out |
| 3 | Lc | 74HC595 pin 12 (latch / storage clock) | GPIO18 | out |
| 4 | Sc | 74HC595 pin 11 (shift clock). The firmware also clocks the 74HC165 with it ("SHARED with buttons") | GPIO17 | out |
| 5 | A | 74HC595 pin 14 (serial data input `A`) | GPIO16 | out |
| 6 | Q7 | 74HC165 serial output `Q7` | GPIO15 (pull-up) | in |
| 7 | GND | ground | GND | |

(`leds.h` labels pin 5 as "A (DATA) (74hc165)". The annotated photo traces `A` to pin 14 of the
HC595, which the MC74HC595A datasheet calls the serial data input `A`, and the firmware drives LED data
on that pin.)

```
 ESP32-S3                         7-pin rim connector              Rim board
 3V3     ───────────────────────── 1 Vcc ─────────────────────────  74HC165 + 74HC595 VCC
 GPIO8   ── PL ──────────────────► 2 PL  ─────────────────────────► 74HC165  PL   (pin 1)
 GPIO18  ── latch ───────────────► 3 Lc  ─────────────────────────► 74HC595  latch clock (pin 12)
 GPIO17  ── shared shift clock ──► 4 Sc  ──────────────┬──────────► 74HC595  shift clock (pin 11)
                                                       └──────────► 74HC165  clock (CP)
 GPIO16  ── LED data ────────────► 5 A   ─────────────────────────► 74HC595  serial in A (pin 14)
 GPIO15  ◄─ buttons Q7 ─────────── 6 Q7  ◄──────────────────────── 74HC165  Q7
 GND     ───────────────────────── 7 GND ─────────────────────────  GND
```

### Shared clock and timing

* GPIO17 is shared by the LED task and the wheel button task. Access goes through the binary semaphore
  `shift_clock_semaphore` (`take_shift_clock()` / `release_shift_clock()` in `src/shared_pins.cpp`).
  The button reader waits up to 50 ms for it and the LED writer up to 100 ms. On timeout that cycle is
  skipped and a warning is logged.
* **Button read** (`ButtonController::read_buttons()`): pulse `PL` low for 50 µs, set it high, drive
  `CLK_INH` (GPIO10) low, then for each of the 8 bits sample `Q7` and pulse the clock (50 µs high,
  50 µs low). Scan period: 20 ms.
* **LED write** (`LedController::update_leds()`): shift 16 bits, high byte first, MSB first, with
  1 µs clock pulses, then pulse the latch. Bit *i* of the 16-bit state is LED *i*. `NUM_LEDS` = 10, so
  bits 0…9 are used. The repo does not document how the rim board routes the 595 outputs to the
  10 LEDs (only one HC595 is visible in the photo).

### Wheel button bits (`button_controller`, 8 bits)

| Bit | Value | Button (name in `main.cpp`) |
| :-: | ---: | --- |
| 0 | 1 | left paddle |
| 1 | 2 | right paddle |
| 2 | 4 | right button top |
| 3 | 8 | right button center |
| 4 | 16 | right button bottom |
| 5 | 32 | left button top |
| 6 | 64 | left button center |
| 7 | 128 | left button bottom |

[architecture.md](architecture.md#hid-input-report-11-bytes) shows how these bits map to HID buttons.

---

## 5. Pedals (DB9)

Pedal connector wiring, from `images/f4k9WWs.png` (G27/G29/G920 pedals). Each pedal is a
potentiometer between GND and the supply pins, with the wiper on the signal pin.

| DB9 pin | Wire colour | Function | ESP32-S3 |
| :-: | --- | --- | --- |
| 1 | black | GND | GND |
| 2 | orange | Gas (throttle) wiper | **GPIO4** (ADC1 ch 3) |
| 3 | white | Brake wiper | **GPIO5** (ADC1 ch 4) |
| 4 | green | Clutch wiper | **GPIO6** (ADC1 ch 5) |
| 5, 7, 8 | – | not used | – |
| 6 | red | pot supply ("5v" in the original) | **3.3 V**, not 5 V |
| 9 | red | pot supply ("5v" in the original) | **3.3 V**, not 5 V |

The wiring image notes: *"Pins 6 and 9 must be connected."*

```
                       3V3  (NOT 5 V: ESP32-S3 ADC pins are not 5 V tolerant)
                        │
     DB9 pin 6/9 ───────┴──────────┬────────────────┬────────────────┐
                                  ┌┴┐              ┌┴┐              ┌┴┐
                            Gas   │ │◄── pin 2  Brk │ │◄── pin 3  Clt │ │◄── pin 4
                                  │ │    │          │ │    │          │ │    │
                                  └┬┘    │          └┬┘    │          └┬┘    │
     DB9 pin 1  GND ───────────────┴─────┼───────────┴─────┼───────────┴─────┼───── GND
                                         │                 │                 │
                                         ▼                 ▼                 ▼
                                      GPIO4             GPIO5             GPIO6
                                    (throttle)          (brake)          (clutch)
```

> ⚠️ **3.3 V vs 5 V.** The stock G27 feeds the pedal pots from 5 V. With 5 V on pins 6/9, a fully
> released or pressed pedal can put up to 5 V on GPIO4/5/6, which the ESP32-S3 does not tolerate.
> Feed pins 6/9 from 3.3 V, or divide the wiper signals. The repo does not record which supply the
> current build uses. If you change the supply or the wiring, recalibrate (below).

### ADC setup and calibration (`src/main.cpp`)

* ADC1 oneshot, 12 bit, `ADC_ATTEN_DB_12` (about 0…3.1 V full scale per the code comment). One sample
  per pedal per report (every 2 ms).
* Each pedal is smoothed with a 4-sample moving average (`PEDAL_FILTER_SAMPLES = 4`).
* Mapping to the 8-bit HID axis, clamped to 0…255:

  ```
  value = 255 × (adc − adc_min) / (adc_max − adc_min)
  ```

| Pedal | `adc_min` (fully pressed) | `adc_max` (released) | HID usage |
| --- | ---: | ---: | --- |
| Throttle | **270** | **3412** | Z (report byte 5) |
| Brake | **580** | **3412** | Rz (report byte 6) |
| Clutch | **580** | **3412** | Y (report byte 7) |

* **HID value 255 = released, 0 = fully pressed** (the G27 convention).
* From the calibration comment: *"throttle reached 93% (adc~240), brake & clutch 84% (adc~546)"*
  before the current minimums were chosen (commit `185e7a7`).

To recalibrate: read the raw ADC values with the pedal released and fully pressed, then edit the
`map_pedal(...)` arguments in `g27_wheel_task()`.

---

## 6. H-pattern shifter

| Signal | ESP32-S3 |
| --- | --- |
| Shifter X position (pot) | GPIO9 (ADC1 ch 8) |
| Shifter Y position (pot) | GPIO10 (ADC1 ch 9), [shared with CLK_INH](#8-the-gpio10-conflict-shifter-y-vs-clk_inh) |
| Buttons 74HC165 chain `PL` | GPIO41 |
| Buttons 74HC165 chain clock | GPIO39 (own clock, not shared) |
| Buttons 74HC165 chain `Q7` | GPIO40 (pull-up) |
| Push-down (reverse) | bit 14 of the 16-bit chain word |

The repo does not document the shifter cable/DB9 pinout. `images/shifter.xcf` contains a photo of the
shifter PCB.

### Shifter button bits (`shifter_button_controller`, 16 bits, own clock)

| Bit | Value | Function (name in `main.cpp`) |
| :-: | ---: | --- |
| 0 | 1 | D-pad up |
| 1 | 2 | D-pad down |
| 2 | 4 | D-pad left |
| 3 | 8 | D-pad right |
| 4 | 16 | black button down |
| 5 | 32 | black button left |
| 6 | 64 | black button right |
| 7 | 128 | black button up |
| 8 | 256 | first red button |
| 9 | 512 | fourth red button |
| 10 | 1024 | second red button |
| 11 | 2048 | third red button |
| 14 | 16384 | **stick pushed down** (`shifter_down`) |
| 12, 13, 15 | – | unused |

### Gear detection (`g27_wheel_task()` in `src/main.cpp`)

The raw 12-bit readings are centred on a fixed neutral point and clamped:

```
dx = clamp(adc_X − 2700, −1000, +1000)        // neutral_x = 2700
dy = clamp(adc_Y − 2700, −1000, +1000)        // neutral_y = 2700
```

| Constant | Value | Meaning |
| --- | ---: | --- |
| `neutral_x`, `neutral_y` | 2700 | ADC value at neutral (both axes) |
| `X_THRESHOLD` | 400 | \|dx\| needed for an odd/even gear |
| `Y_THRESHOLD` | 400 | dy that separates the three gate columns |
| `NEUTRAL_ZONE` | 200 | \|dx\| < 200 **and** \|dy\| < 200 → neutral, no gear |
| `GEAR4_X_THRESHOLD` | **750** | 4th gear needs dx < −750 instead of −400 |

| Gear | dy | dx | Push-down |
| :-: | --- | --- | --- |
| 1 | dy < −400 | dx > +400 | – |
| 2 | dy < −400 | dx < −400 | – |
| 3 | −400 ≤ dy ≤ +400 | dx > +400 | – |
| 4 | −400 ≤ dy ≤ +400 | **dx < −750** | – |
| 5 | dy > +400 | dx > +400 | – |
| 6 | dy > +400 | dx < −400 | **not** pressed |
| R | dy > +400 | dx < −400 | pressed |

Each gear also requires "not in the neutral zone". Positions that match no row (for example
200 ≤ |dx| ≤ 400) report no gear, which the host treats as neutral.

The same zones as a map. This is the stock G27 gate if +dx points towards the 1-3-5 row and +dy
towards the 5-6 column. The ASCII drawing in `main.cpp` shows the same layout rotated by 90°.

```
                      dy < −400             −400 ≤ dy ≤ +400            dy > +400

   dx > +400              1                         3                        5
                          │                         │                        │
                          │                   ┌───────────┐                  │
                          │                   │  NEUTRAL  │                  │
   ───────────────────────┼───────────────────│ |dx|<200  │──────────────────┼────────
                          │                   │ |dy|<200  │                  │
                          │                   └───────────┘                  │
                          │                         │                        │
   dx < −400              2                         │                    6  (no push-down)
                                                    │                    R  (push-down)
   dx < −750                                        4
```

**Why 4th gear has a bigger margin:** gear 4 is in the middle column, straight below neutral. A small
backward drift of the stick at rest could cross dx = −400 and report a false 4th gear. Commit `185e7a7`
moved that threshold to −750 (`GEAR4_X_THRESHOLD`).

**Raw values in the HID report:** bytes 8 and 9 carry the raw shifter X/Y as `adc >> 4` (0…255).
Neutral 2700 is ≈ 168 (0xA8). You can recalibrate from a HID dump without a debug build. The firmware
also logs `Shifter: X=… Y=…` with `ESP_LOGD` about once per second, but with the current sdkconfig
(`CONFIG_LOG_MAXIMUM_LEVEL=3`, INFO) that line is compiled out.

---

## 7. USB and dev-board connections

* **Native USB (GPIO19/20)**: TinyUSB device, emulating the G27 HID device `046d:c29b`. In daily use
  this is the **only** cable that should be connected. The USB configuration descriptor declares the
  device as bus-powered, 98 mA.
* **USB-UART bridge** (the dev board's CH343, `1a86:55d3` on this setup, UART0 at 115200): logs and
  flashing. Its DTR/RTS lines drive EN and GPIO0 through the board's auto-reset circuit. See
  [troubleshooting](troubleshooting.md#the-wheel-shows-up-as-303a1001-instead-of-046dc29b) for what
  happens when both cables are plugged in.

PlatformIO targets `board = esp32-s3-devkitm-1` with 2 MB flash (`CONFIG_ESPTOOLPY_FLASHSIZE_2MB`).

---

## 8. The GPIO10 conflict: shifter Y vs CLK_INH

GPIO10 is assigned twice:

* `include/buttons.h`: `DEFAULT_BUTTONS_CLK_INH_PIN = GPIO10`, the clock-inhibit output for the wheel
  74HC165, configured as an output by `ButtonController::init_gpio()` and driven low before each read.
* `src/main.cpp`: `SHIFTER_Y_CHANNEL = ADC_CHANNEL_9`, which is GPIO10.

`cpp_app_main()` initialises the buttons first and the ADC afterwards, so the ADC setup puts the pad
in analog mode after it was configured as an output. The code comments (review finding H5, commit
`ced4724`) leave the pins unchanged on purpose until the schematic is checked. At boot the firmware logs:

```
GPIO10 is both wheel button CLK_INH and shifter Y ADC input (review H5), check the schematic
```

Observations relevant to the fix:

* The 7-pin rim connector (section 4) has **no** CLK_INH / CE line. The rim board's 74HC165 `CE` must
  therefore be strapped on that board, which suggests the firmware's CLK_INH handling may be
  unnecessary. This is not verified against a schematic.
* The shifter's gear detection depends on the GPIO10 ADC reading. Any change here must keep shifter Y
  on an ADC1 pin (GPIO1–GPIO10).
