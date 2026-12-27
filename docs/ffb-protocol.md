# Logitech force feedback protocol support

The reference is the **Logitech Force Feedback Protocol V1.5** (December 21, 2015), in
`images/protocol.pdf`. The firmware implements the **classic force feedback** protocol (section 3 of
the PDF), which the G25/G27 generation uses. The **HID++ force feedback** protocol (section 4, used by
the G920) is **not** implemented.

Code:

* Command dispatch: `process_ffb_command()` and `process_extended_command()` in `src/main.cpp`. They
  run in the TinyUSB task: no blocking, no per-packet logging.
* Effect engine: `FfbController` in `src/ffbController.cpp`, with the types in `include/ffbTypes.h`.
* FFB loop and motor: `WheelController::monitor_task_func()` in `src/wheel_controller.cpp`.

## Output report format

Every output report is **7 bytes**. Shorter reports are ignored.

```
byte 0 : F3 F2 F1 F0 | CMD      F = force slot mask (slots 0..3), CMD = command (Table 3)
byte 1 : FORCE_TYPE or CMD_PARAM
byte 2..6 : parameters
```

Extended commands use byte 0 = `0xf8` (F = 1111, CMD = 0x8) and put `EXT_CMD` in byte 1.

They are accepted on the HID interrupt OUT endpoint (`0x01`) and as `SET_REPORT(Output)` on EP0. On
Linux `/dev/hidraw*`, prefix them with a report ID byte `0x00` (the device has no report IDs).

## Commands (protocol.pdf Table 3)

| CMD | Name | Status | Notes |
| :-: | --- | --- | --- |
| `0x00` | Download Force | ✅ | Stores type and parameters in the selected slots. The play state is unchanged and the effect state is reset |
| `0x01` | Download and Play Force | ✅ | Store, then start the selected slots |
| `0x02` | Play Force | ✅ | Starts the slots. Slots that were stopped restart time-based effects from their initial level |
| `0x03` | Stop Force | ✅ | `f3 00 00 00 00 00 00` stops all four slots |
| `0x04` | Default Spring On | ✅ | Only if F = 0000 or F0/F1 is set ("spring X"). F2/F3 (spring Y) does not exist on a wheel |
| `0x05` | Default Spring Off | ✅ | Same selection rule |
| `0x08` | Normal mode / extended command | ✅ | F = 1111 → extended command (below). F = 0000 ("restore normal mode") is accepted; reports are always normal |
| `0x09` | Set LED | ✅ | `byte1 & 0x1F` is mapped to the RPM LED pairs, the same as EXT_CMD 0x12 |
| `0x0a` | Set Watchdog | ✅ | `byte1` = number of main loops (2 ms each) without an output report before all forces stop. 0 = off |
| `0x0b` | Raw Mode | ⛔ ignored | Raw report formats are device specific and not implemented |
| `0x0c` | Refresh Force | ✅ | Updates parameters but keeps play state and the current level of time-based effects. If the type changes, the effect restarts cleanly |
| `0x0d` | Fixed Time Loop | accepted, no-op | The FFB loop always runs at a fixed 2 ms |
| `0x0e` | Set Default Spring | ✅ | `byte2` = K1, `byte3` = K2 (3-bit classic coefficients), `byte4` = CLIP |
| `0x0f` | Set Dead Band | accepted, no-op | The axis is always clipped at the ends of its travel |

## Force types (protocol.pdf Table 23)

Every force type is implemented. Each of the 4 slots holds one effect. The slot outputs and the
default spring are **summed**, then the total is clamped to ±1.0 (full motor torque).

| Type | Name | Parameters (bytes 2–6) | Implementation notes |
| :-: | --- | --- | --- |
| `0x00` | Constant | level of slot *i* in byte 2+*i* | Level 0…255, no force at 127.5 |
| `0x01` | Spring | D1, D2, K2·16+K1, S2·16+S1, CLIP | Dead band [D1, D2] in 8-bit axis units. Classic K table (Table 27): 0.25, 0.5, 0.75, 1, 1.5, 2, 3, 4 |
| `0x02` | Damper | K1, S1, K2, S2 | K1/S1 apply when moving left, K2/S2 when moving right. S = 0 opposes motion |
| `0x03` | Auto-centering spring | K1, K2, CLIP | Centre 127.5 ± 1 |
| `0x04` / `0x05` | Sawtooth up / down | L1 (max), L2 (min), L0 (initial), 0, T3·16+INC | |
| `0x06` | Trapezoid | L1, L2, T1, T2, T3·16+S | Hold L1 → fall → hold L2 → rise |
| `0x07` | Rectangle | L1, L2, T1, T2, P (phase) | |
| `0x08` | Variable | L1, L2, T1·16+S1, T2·16+S2, D2·16+D1 | Only slots F0 and F2, as in the spec |
| `0x09` | Ramp | L1, L2, D, T·16+S | Stops playing once the target level is reached |
| `0x0a` | Square wave | A, T low byte, T high byte, N periods (0 = 256) | Stops after N periods |
| `0x0b` | High-resolution spring | D1[10:3], D2[10:3], K2·16+K1, D2[2:0]·32+S2·16+D1[2:0]·2+S1, CLIP | 11-bit dead band. K 0…15 mapped linearly to 0…4 |
| `0x0c` | High-resolution damper | K1, S1, K2, S2, CLIP | CLIP 0 = not used (no clipping) |
| `0x0d` | High-resolution auto-centering spring | K1, K2, CLIP | |
| `0x0e` | Friction | K1, K2, CLIP, S2·16+S1 | Builds up over a small velocity, then decays with speed |

Time-based effects count in **main loops** of `FFB_MAIN_LOOP_MS` = 2 ms, the Logitech "fixed loop"
period (protocol.pdf Table 18).

Engine conventions (`ffbController.cpp`):

* **Sign:** a positive normalized force (level > 127.5) pushes the wheel towards the **0 (left)** end
  of the axis (protocol Table 22). The FFB loop applies `move(-force)`, where positive `move()` is right.
* **Position** is evaluated in 8-bit axis units (0 = left, 255 = right, centre 127.5) over the
  **selected wheel range**. A spring dead band therefore scales with the range, as on the real wheel.
* **Velocity** (for damper/friction): axis units per main loop, low-pass filtered (α = 0.25) and scaled
  by `kDamperVelocityScale = 64` before the K coefficient. Tunable in the code.
* **Soft end stop:** past the selected range the engine adds a restoring force that grows linearly with
  the overshoot (`kEndStopGain = 40`, full force about 11° past the end at 900°). This keeps the wheel
  inside a smaller range, for example 200°.
* Any non-finite value forces 0 output.

## Default spring / autocenter

* At **power-up the default spring is off** (`default_spring{false, 0, 0, 0}`), and `reset()` restores
  that.
* The host enables autocenter with CMD `0x0e` (K1, K2, CLIP) plus CMD `0x04`. CMD `0x05` disables it.
  The default spring is a centred spring (127.5 ± 1) with the classic K table.
* Hosts can also use the auto-centering spring force types `0x03` / `0x0d` in a slot.
* On Linux, the `hid-lg4ff` driver's autocenter (`FF_AUTOCENTER`, sysfs `autocenter` where present)
  sends these commands.

## Extended commands (byte 0 = `0xf8`, protocol.pdf Table 52)

| EXT_CMD | Name | Status | Effect in this firmware |
| :-: | --- | --- | --- |
| `0x01` | Change Mode to Driving Force Pro | ✅ | Switch identity to DFP (`c298`) **with USB detach** |
| `0x02` | Change Wheel Range to 200 Degrees | ✅ | `set_wheel_range(200)` |
| `0x03` | Change Wheel Range to 900 Degrees | ✅ | `set_wheel_range(900)` |
| `0x09` | Change Device Mode | ✅ | `byte2` = DEVICE (0…4), `byte3` bit 0 = DETACH |
| `0x0a` | Revert Identity | ✅ | `byte2` bit 0. **Persisted in NVS** (`g27` / `revert_id`, default 1) |
| `0x10` | Switch to G25 Identity with USB Detach | ✅ | PID `c299`, with detach |
| `0x11` | Switch to G25 Identity without USB Detach | ✅ | PID `c299`, applied at the next enumeration |
| `0x12` | Set RPM LEDs | ✅ | `byte2 & 0x1F` = LED pattern |
| `0x81` | Wheel Range Change | ✅ | `byte2` = RANGE[7:0], `byte3` = RANGE[15:8], clipped to **40…900** |

### Wheel range

* **Default: 900°** (`WHEEL_RANGE`) at every power-up. The value is not persisted.
* `set_wheel_range()` clips to `WHEEL_RANGE_MIN` … `WHEEL_RANGE_MAX` = 40 … 900 (protocol 3.3.9) and
  updates both the reported axis and the FFB engine.
* Effects of a smaller range:
  1. The input report scales the wheel position by `900 / range`, so the full HID axis covers ±range/2
     and saturates beyond it.
  2. The FFB soft end stop pushes back at ±range/2.

  If software sets 200° when you expect 900°, steering becomes about 4.5× more sensitive and the wheel
  stops at ±100°. See [troubleshooting](troubleshooting.md#steering-is-extremely-sensitive-on-windows).
* ⚠️ If you shrink the range while the wheel is outside the new limits, the end stop immediately
  applies up to full force.

Example raw packets (as written to `/dev/hidrawN`, with the leading report ID `00`):

```
00 f8 81 84 03 00 00 00     # range 900° (0x0384)
00 f8 81 c8 00 00 00 00     # range 200° (0x00c8)
00 f8 12 1f 00 00 00 00     # all RPM LEDs on
00 f8 12 00 00 00 00 00     # all RPM LEDs off
00 f3 00 00 00 00 00 00     # stop all forces (F = 1111, CMD = 0x03)
```

### RPM LEDs

`LedController::set_rpm_pattern()`: bit *i* (0…4) of the 5-bit pattern lights LED *i* **and** LED
`9 − i` (mirrored from both ends; bit 0 = the outermost pair). It also switches the LED controller to
static mode. Both EXT_CMD `0x12` and classic CMD `0x09` use it. At power-up all LEDs are off until the
host sets them. On USB detach for an identity switch they are cleared.

On Linux, `hid-lg4ff` exposes the LEDs as LED-class devices `…::RPM1` … `…::RPM5`.

### Identity / mode switching

| DEVICE | Mode | PID |
| :-: | --- | --- |
| 0 | Driving Force EX | `c294` |
| 1 | Driving Force Pro | `c298` |
| 2 | G25 | `c299` |
| 3 | Driving Force GT | `c29a` |
| 4 | **G27 (native, power-up default)** | `c29b` |

* A switch **with detach** (handled by the `usb_mode` task) stops all forces and clears the LEDs, calls
  `tud_disconnect()`, waits 200 ms (`MODE_DETACH_TIME_MS`), changes `idProduct` and calls
  `tud_connect()`.
* A switch **without detach** only changes the descriptor. The new PID appears at the next enumeration.
* **Only `idProduct` changes.** `bcdDevice` stays `0x1238`, so hosts still identify a G27 (Table 94),
  and the input/output report layout stays G27 native. The DF-EX/DFP/G25/DFGT report formats are
  *not* reproduced (they could not be verified against real captures).
* **Revert identity:** when the flag is 1 (default) and the host resets the USB bus while the device is
  in a non-G27 mode, the firmware switches back to G27 with a detach. The re-enumeration caused by the
  firmware's own switch does not trigger a revert.

## Safety mechanisms

| Mechanism | Where | Behaviour |
| --- | --- | --- |
| Homing gate | `WheelController::move()` | Motor output is ignored until homing has succeeded. If homing fails, FFB stays disabled |
| USB bus reset / disconnect | `mode_task` | `ffb_controller.reset()`: all slots cleared, default spring off, watchdog off |
| Watchdog (CMD `0x0a`) | `FfbController::update()` | After N main loops without an output report: slots stopped, default spring off |
| Total force clamp | `update()` | Sum clamped to ±1.0, non-finite → 0 |
| Motor dead band | `drive()` | \|force\| < 0.01 → motor stopped |

## Wheel homing (power-up calibration)

The G27 has no index pulse, so the firmware finds the mechanical end stops at every boot
(`WheelController::homing_task_func`, task `wheel_home`):

1. **Left end stop:** `left()` (full power, PWM 255 on `MOT_A`), wait 1 s, then poll the encoder every
   100 ms. When 10 polls in a row change by fewer than 5 counts, that is the limit. The search gives up
   after 15 s (`kLimitTimeoutMs`).
2. **Right end stop:** the same with `right()`.
3. **Sanity check:** the travel must be at least 200 counts (`kMinTravelCounts`). Otherwise
   `Homing failed: travel too small` (motor not driving, or encoder not counting).
4. `center = (left + right) / 2`, `half_span = (right − left) / 2`. The sign of `half_span` absorbs the
   encoder polarity.
5. **`move_to_center()`** (commit `396f6a4`): a proportional move every 5 ms with

   | Constant | Value | Purpose |
   | --- | ---: | --- |
   | `kP` | **3.5** | power per unit of normalized error (error / half_span) |
   | `kMinPower` | **0.25** | stiction floor: smaller commands are raised to ±0.25 to overcome gearbox stiction near the centre |
   | `kMaxPower` | **0.75** | centring speed limit |
   | `kSettleSamples` | 10 | consecutive samples within tolerance to finish |
   | tolerance | max(10 counts, 0.5 % of half span) | |
   | timeout | 5000 ms | A timeout is logged but not fatal. The calibration is still valid |

   `drive()` then maps the command to PWM (`50 + |cmd| × 205`).
6. Set `homed = true` and start the 2 ms FFB loop (`wheel_mon`).

Until step 6 the HID wheel axis reports the centre (0x2000). Log lines to look for (tag `wheel_ctrl`):
`Left limit found at position`, `Homing complete: left=…, right=…, center=…, half span=…`,
`Reached center position`, or `Homing failed, force feedback stays disabled`.
