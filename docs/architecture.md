# Firmware architecture

The firmware is an ESP-IDF application, built with PlatformIO, for the ESP32-S3. Through TinyUSB it
presents itself as a **Logitech G27 Racing Wheel** (`046d:c29b`) and implements the Logitech classic
force feedback protocol on top of the original G27 mechanics. The host should not be able to tell it
apart from the original main board.

* Framework: ESP-IDF 5.3.2 (`dependencies.lock`), PlatformIO `platform = espressif32`,
  `framework = espidf`.
* USB: `espressif/esp_tinyusb` 1.2.0 + `espressif/tinyusb` 0.15.0~1 (`src/idf_component.yml`). HID class
  only; CDC, MSC and MIDI are disabled in `sdkconfig.defaults`.
* **FreeRTOS tick: 1 kHz** (`CONFIG_FREERTOS_HZ=1000`, commit `d75e5ad`). The 2 ms report and FFB
  periods (`REPORT_PERIOD_MS`, `FFB_MAIN_LOOP_MS`) are exact only at ≥ 500 Hz. At the old 100 Hz tick,
  `pdMS_TO_TICKS(2)` rounded to 0 and the `max(1, …)` guards stretched both periods to 10 ms.

## Source layout

| File | Responsibility |
| --- | --- |
| `src/main.c` | `app_main()`: sets log level INFO and calls `cpp_app_main()` |
| `src/main.cpp` | USB descriptors, HID report descriptor, the 11-byte input report, ADC (pedals + shifter), gear detection, the FFB / extended command dispatcher, USB identity (mode) switching with NVS persistence, boot sequence |
| `src/wheel_controller.cpp`, `include/wheel_controller.h` | Quadrature encoder (PCNT), motor PWM (LEDC), homing, wheel range, the **FFB loop task** |
| `src/ffbController.cpp`, `include/ffbController.h`, `include/ffbTypes.h` | Logitech classic FFB effect engine: 4 force slots + default spring, evaluated once per main loop |
| `src/buttons.cpp`, `include/buttons.h` | `ButtonController`: 74HC165 readers (wheel rim and shifter) |
| `src/leds.cpp`, `include/leds.h` | `LedController`: 74HC595 RPM LED writer |
| `src/shared_pins.cpp`, `include/shared_pins.h` | Shared shift clock (GPIO17) + its semaphore |
| `src/Kconfig.projbuild`, top-level `CMakeLists.txt` (`project(tusb_sdmmc)`) | Left over from the ESP-IDF TinyUSB MSC/SD-card example the project started from (hence the repo name). Not used by the wheel firmware |

## Boot sequence (`cpp_app_main()`)

1. `init_nvs()`: initialise NVS and load the persisted *revert identity* flag (`g27` / `revert_id`,
   default 1).
2. `shared_pins_init()`: create the shift-clock semaphore and set GPIO17 as an output.
3. `wheel_controller.init()`: encoder (PCNT + pull-ups) and motor PWM (duty 0, **motor off**).
4. `led_controller.init()`, `button_controller.init()`, `shifter_button_controller.init()`.
5. `init_adc()`: ADC1 channels 3, 4, 5, 8, 9 (runs after the buttons; see the GPIO10 note in
   [hardware.md](hardware.md#8-the-gpio10-conflict-shifter-y-vs-clk_inh)).
6. Create the mode queue and set the device descriptor to the G27 identity.
7. `tinyusb_driver_install()`: the host sees the wheel right away.
8. Start the tasks: `usb_mode`, `g27_task`, `led_task`, `btn_task_8`, then (after 100 ms) `btn_task_41`.
9. `wheel_controller.home()`: start the asynchronous **homing** task (moves the wheel). It starts the
   FFB loop when it is done. Until then the wheel axis reports centre (0x2000) and FFB output is ignored.

> ⚠️ Every power-up or reset runs homing, which **turns the wheel to both end stops**. That includes
> flashing, a DTR/RTS reset from a serial monitor, and the companion UI's "Reset ESP32" button. Keep
> hands off the rim.

## FreeRTOS tasks

| Task name | Created by | Stack | Prio | Period | Role |
| --- | --- | ---: | :-: | --- | --- |
| `TinyUSB` | `esp_tinyusb` (`tusb_tasks.c`) | 4096 | 5 | event driven | USB device stack. Runs the HID callbacks, so **FFB commands are parsed in this task** (`tud_hid_set_report_cb` → `process_ffb_command`) |
| `g27_task` | `main.cpp` `g27_wheel_task` | 4096 | 5 | **2 ms** (`vTaskDelayUntil`) | Wheel/HID task: reads the ADCs, filters pedals, detects the gear, builds the 11-byte report and sends it with `tud_hid_report()` |
| `usb_mode` | `main.cpp` `mode_task` | 3072 | 4 | 5 ms queue poll | USB identity (PID) switching with detach, revert-identity flag, USB bus-reset detection → `ffb_controller.reset()` |
| `wheel_home` | `WheelController::home()` | 4096 | 5 | one-shot | Homing: finds both end stops, computes the centre, `move_to_center()`, then starts `wheel_mon` and deletes itself |
| `wheel_mon` | `WheelController::start_monitoring()` | 4096 | **6** | **2 ms** (`FFB_MAIN_LOOP_MS`) | **FFB loop / monitor**: `force = ffb_controller.update(position)` → `move(-force)`. Highest application priority |
| `led_task` | `LedController::start_led_task()` | 4096 | 5 | 5 ms loop | Shifts the LED state out when it changes, and at least every 500 ms. Demo animations step every 100 ms but are off by default |
| `btn_task_8` | `button_controller.start_button_task()` | 4096 | 5 | 20 ms (`vTaskDelay`) | Wheel-rim buttons (74HC165, `PL` = GPIO8, shared clock) |
| `btn_task_41` | `shifter_button_controller.start_button_task()` | 4096 | 5 | 20 ms | Shifter buttons (74HC165 chain, `PL` = GPIO41, own clock GPIO39) |

The button task name is `btn_task_<PL pin>`. The input report runs at 500 Hz, but button states only
change every ~20 ms. Pedals and shifter position are sampled in every report.

## Module relationships

```mermaid
flowchart LR
    subgraph Host
        H[Game / driver<br/>hid-lg4ff, Logitech Profiler]
    end

    subgraph ESP32-S3
        TUSB[TinyUSB task<br/>HID callbacks]
        MODE[usb_mode<br/>identity / USB reset]
        RPT[g27_task<br/>2 ms input report]
        FFB[FfbController<br/>4 slots + default spring]
        WC[WheelController<br/>encoder, PWM, range]
        MON[wheel_mon<br/>2 ms FFB loop]
        HOME[wheel_home<br/>homing, one-shot]
        LED[LedController<br/>led_task]
        BTN[ButtonController x2<br/>btn_task_8 / btn_task_41]
        ADC[ADC1 oneshot<br/>pedals + shifter]
        SEM((shift clock<br/>semaphore))
    end

    H -- "OUT reports (7 bytes)" --> TUSB
    TUSB -- "CMD 0x00-0x0f" --> FFB
    TUSB -- "EXT 0x02/0x03/0x81 range" --> WC
    TUSB -- "EXT 0x12 / CMD 0x09 LEDs" --> LED
    TUSB -- "EXT 0x01/0x09/0x0a/0x10/0x11" --> MODE
    MODE -- "reset() on bus reset" --> FFB
    WC -- "set_wheel_range_normalized" --> FFB
    HOME --> WC
    HOME -- "start_monitoring()" --> MON
    MON -- "update(position)" --> FFB
    MON -- "move(-force)" --> WC
    ADC --> RPT
    BTN --> RPT
    WC -- "position, range" --> RPT
    RPT -- "IN report (11 bytes)" --> H
    LED --- SEM
    BTN --- SEM
```

Concurrency:

* `FfbController` is written from the TinyUSB task and read by `wheel_mon`. All shared state sits behind
  a `portMUX` spinlock. `update()` works on a snapshot and writes the effect run-time state back only
  for slots the host did not replace in the meantime (generation counters).
* Mode switches are queued from the USB callback to `usb_mode`. The callbacks never block, and
  `tud_disconnect()` / `vTaskDelay()` run outside TinyUSB.
* The published input report (for `GET_REPORT`) is copied under a spinlock.
* GPIO17 (shared shift clock) is serialised by `shift_clock_semaphore` between `led_task` and
  `btn_task_8`.

## USB identity

| Field | Value |
| --- | --- |
| VID / PID | `046d` / `c29b` (G27 native, power-up default) |
| `bcdDevice` | `0x1238`. protocol.pdf Table 94: a G27 is identified by `(bcdDevice & 0xfff0) == 0x1230`, also in compatibility modes |
| Manufacturer / Product / Serial | `Logitech, Inc.` / `G27 Racing Wheel` / `G27-ESP32S3` |
| `bcdUSB` | 0x0200, full speed |
| Configuration | 1 interface (HID, `bcdHID` 0x0111), bus-powered, 98 mA |
| Endpoints | IN `0x81` and OUT `0x01`, interrupt, 16 bytes, `bInterval` 2 (500 Hz) |

Compatibility modes (see [ffb-protocol.md](ffb-protocol.md#identity--mode-switching)) change only
`idProduct`. The report layout always stays the G27 native one.

## HID input report (11 bytes)

Report ID 0 (none). Layout from the HID report descriptor and `g27_wheel_report_t`:

| Byte | Bits | Content |
| :-: | --- | --- |
| 0 | 0–3 | Hat switch (D-pad): 0 = N, 1 = NE, … 7 = NW, **8 = released** |
| 0 | 4–7 | Buttons 1–4 |
| 1 | 0–7 | Buttons 5–12 |
| 2 | 0–7 | Buttons 13–20 |
| 3 | 0–1 | Buttons 21–22 |
| 3 | 2–7 | Wheel X[5:0] |
| 4 | 0–7 | Wheel X[13:6]. 14-bit wheel axis 0…16383, centre 0x2000 |
| 5 | | Throttle (usage Z), 255 = released |
| 6 | | Brake (usage Rz), 255 = released |
| 7 | | Clutch (usage Y), 255 = released |
| 8 | | Shifter X raw (`adc >> 4`), vendor usage `ff00:1` |
| 9 | | Shifter Y raw (`adc >> 4`), vendor usage `ff00:1` |
| 10 | 0 | Button 23 = **reverse gear** |
| 10 | 1–7 | Vendor bits: bits 2, 3, 4 and 7 are always set (`0x9C`), bit 6 = stick pushed down |

Wheel axis: `position = get_position_zero_centered() × (900 / range)`, clamped to ±1, then mapped to
0…0x3FFF. The axis therefore covers the selected range (default 900°) and saturates beyond it. It
reads 0x2000 until homing has completed.

### HID button numbers

| HID button | Source | HID button | Source |
| :-: | --- | :-: | --- |
| 1 | shifter black button down | 13 | gear 1 |
| 2 | shifter black button left | 14 | gear 2 |
| 3 | shifter black button right | 15 | gear 3 |
| 4 | shifter black button up | 16 | gear 4 |
| 5 | right paddle | 17 | gear 5 |
| 6 | left paddle | 18 | gear 6 |
| 7 | wheel right button top | 19 | wheel right button center |
| 8 | wheel left button top | 20 | wheel right button bottom |
| 9 | shifter second red button | 21 | wheel left button center |
| 10 | shifter third red button | 22 | wheel left button bottom |
| 11 | shifter fourth red button | 23 | reverse (gear R) |
| 12 | shifter first red button | hat | shifter D-pad |

(The numbers are the 1-based HID usages of the report descriptor. Some comments in `main.cpp` use a
different numbering. The input mapping follows <https://gimx.fr/wiki/index.php?title=G27_PS3>, as
noted in the code.)

## Other HID reports

* **Output report**: 7 bytes, vendor usage `ff00:2`, the Logitech classic FFB command format. Accepted on
  the interrupt OUT endpoint and as `SET_REPORT(Output)` on EP0.
* **Feature report**: the descriptor declares 144 bytes, as on the real device. That is larger than
  `CFG_TUD_HID_EP_BUFSIZE` (64), so feature `GET/SET_REPORT` requests **stall** (a known limitation).
* `GET_REPORT(Input)` returns the last published input report.
