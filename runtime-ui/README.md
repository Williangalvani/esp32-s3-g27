# G27 Runtime UI (ESP32-S3)

A local web dashboard to **watch and configure, in real time,** the Logitech G27 that the ESP32-S3
firmware in this repository emulates (USB `046d:c29b`, HID serial/uniq `G27-ESP32S3`). It lives in
`runtime-ui/` inside the firmware repo and has no build step.

- **Backend:** Python 3 standard library + [`aiohttp`](https://docs.aiohttp.org/). No `pyserial`, no
  `python-evdev`: evdev, hidraw, sysfs and the UART are driven with plain `os`/`fcntl`/`termios` calls.
- **Frontend:** plain HTML/CSS/JS in `static/`, no build and no CDN, so it works offline.
- **Address:** **<http://localhost:8727>** (the server binds `127.0.0.1:8727` by default).
- **Platform:** Linux only (it relies on `/sys`, `/dev/input`, `/dev/hidraw*`, `/dev/serial/by-id`,
  `/proc/*/fd` and Linux evdev/tty ioctls).

> ⚠️ The firmware runs **homing** on every power-up or reset: the motor drives the wheel to both end
> stops and back to the centre. The **⟲ Reset ESP32** button and some raw FFB commands cause exactly
> that. Keep hands off the rim.

## Contents

- [Requirements](#requirements)
- [Running](#running)
- [What the dashboard shows](#what-the-dashboard-shows)
- [Architecture](#architecture)
- [Device discovery](#device-discovery)
- [Live telemetry sources](#live-telemetry-sources)
- [Force feedback: backends and safety](#force-feedback-backends-and-safety)
- [Runtime configuration and `config.json`](#runtime-configuration-and-configjson)
- [UART log reader (read-only)](#uart-log-reader-read-only)
- [The "⟲ Reset ESP32" button](#the--reset-esp32-button)
- [Permissions and the udev rule](#permissions-and-the-udev-rule)
- [HTTP API](#http-api)
- [WebSocket `/ws`](#websocket-ws)
- [Tests](#tests)

## Requirements

- Linux with the kernel `hid-logitech` driver (`hid-lg4ff`), which binds to `046d:c29b` as it would to
  a real G27 (see [../docs/usage.md](../docs/usage.md#linux)).
- Python 3.9 or newer (the code uses `str.removeprefix` and `dict | dict`). Developed and tested with
  Python 3.14.
- `aiohttp` 3.9 or newer (the code uses `web.AppKey`). Tested with aiohttp 3.14. Install it from your
  distribution (e.g. `python-aiohttp` on Arch) or with `pip install aiohttp`. There is no
  `requirements.txt`; aiohttp is the only third-party dependency, and `tests/smoke.py` uses it too.
- For full functionality, the [udev rule](#permissions-and-the-udev-rule) (non-root write access to
  `/dev/hidraw*`, the `hid-lg4ff` sysfs attributes and the RPM LEDs). Without it the dashboard still
  runs; controls that need missing permissions are disabled and show why.

## Running

From the firmware repository root:

```sh
cd runtime-ui
./run.sh                         # http://127.0.0.1:8727
./run.sh --host 0.0.0.0          # expose on the LAN (no authentication!)
./run.sh --port 9000             # other port
./run.sh --no-uart               # never open the UART (no log/telemetry, no Reset ESP32)
./run.sh --uart /dev/ttyACM1     # force the UART log port (same as G27_UART=...)
G27_UART=/dev/serial/by-id/usb-1a86_... ./run.sh
G27_MAX_FORCE_PCT=40 ./run.sh    # force safety limit (default 60 %)
./run.sh --config /tmp/g27.json  # other config file (same as G27_CONFIG=...)
```

`run.sh` changes to its own directory and runs `python3 -u -m g27ui.server "$@"`, so it works from any
working directory and passes every argument through.

| Option | Environment variable | Default | Meaning |
|---|---|---|---|
| `--host` | `G27_HOST` | `127.0.0.1` | bind address |
| `--port` | `G27_PORT` | `8727` | TCP port |
| `--uart PATH` | `G27_UART` | auto (see [discovery](#device-discovery)) | force the UART log port |
| `--no-uart` | | off | do not open the UART at all |
| `--config PATH` | `G27_CONFIG` | `runtime-ui/config.json` | config file (axis mapping, force limits) |
| | `G27_MAX_FORCE_PCT` | `60` | overrides `max_force_pct` from the config file (clamped to 0–100) |

In the background: `nohup ./run.sh > server.log 2>&1 &` (`server.log`, `nohup.out` and `config.json`
are git-ignored). Stop with Ctrl+C or SIGTERM. Shutdown stops every force and closes all device
handles. Only one server can bind a given port; use `--port` to run a second one.

## What the dashboard shows

The top bar has status pills (`WS`, `G27`, `evdev`, `hidraw`, `UART`, and a red **RESET DETECTADO**
pill when the telemetry has seen an ESP32 reboot), the **⟲ Reset ESP32** button and a
**■ PARAR FORÇAS** (stop all forces) button. The UI text itself is in Portuguese.

| Panel | Content |
|---|---|
| **Volante & Pedais** (wheel & pedals) | SVG wheel rotated by the steering angle (`(raw/16383·2−1)·range/2`), raw value, clutch/brake/throttle bars, current gear (from evdev) plus the shifter X/Y position (from the UART log, ~1 Hz) drawn over the firmware's gear detection zones, D-pad, the 23 buttons and the paddles. |
| **Configuração** (configuration) | Range (slider 40–900° + presets 200/360/540/720/900), the 5 clickable RPM LEDs + sweep test + all-off, autocenter, global gain (`FF_GAIN`), combine pedals, axis mapping (saved to `config.json`). Controls without the needed permission are disabled, with the reason and a pointer to the udev rule. |
| **Force Feedback** | **STOP ALL FORCES** (button and the **Esc** key, anywhere on the page), constant force −100…+100 % (1/2/3 s, optional "send while dragging"), spring/damper/friction/"sine" tests with low defaults (20–25 %, 1/2/3/5 s), a raw 7-byte command box with presets, the list of active forces and the FFB commands the firmware reported over the UART. |
| **Dispositivo & UART** (device & UART) | Detected paths (evdev, js, hidraw, sysfs, LEDs, UART), R/W permission per path, USB info, the suggested udev rules (with a copy button), firmware telemetry (uptime, resets seen, homing, range, `BTN_CTRL`, FFB commands) and the live UART log with a text filter, "hide periodic lines" and pause. |

### Axis mapping

The firmware's HID report descriptor (`src/main.cpp`) declares the throttle, brake and clutch bytes
with the usages **Z, Rz, Y**, in that order. So the defaults are throttle=`ABS_Z`, brake=`ABS_RZ`,
clutch=`ABS_Y`, all inverted (a released pedal reads 255); steering is `ABS_X`, not inverted. You can
change any role to `ABS_X/Y/Z/RX/RY/RZ` in the UI or with `POST /api/config/mapping`.

Buttons follow the firmware report order: B1..B16 → evdev codes `0x120..0x12f` and B17..B23 →
`0x2c0..0x2c6`. Gears 1–6 are B13–B18, the right/left paddles are B5/B6, and B23 (`0x2c6`,
Byte 10 bit 0) is reverse (`R`). The gear shown is the pressed gear button (`1`–`6`, `R`), or `N`.
As a fallback, if the UART shifter telemetry reported `R` within the last 3 s while no gear button
is pressed, `R` is shown.

## Architecture

```
run.sh                 starts the server (python3 -u -m g27ui.server "$@")
g27ui/server.py        aiohttp app: REST routes, 30 Hz WebSocket stream, static files, CLI options
g27ui/service.py       WheelService: periodic discovery, evdev/hidraw/UART handles, config actions,
                       live-state snapshot, capabilities, ESP32 reset orchestration
g27ui/forces.py        ForceManager: clamping, watchdog, stop-all, evdev -> hidraw fallback
g27ui/ffpackets.py     Logitech 7-byte packets, struct ff_effect/input_event, ioctl numbers, clamps,
                       raw-packet inspection (blocked commands)
g27ui/devio.py         EvdevDevice (ioctls, event reading), HidrawDevice (write-only), sysfs helpers
g27ui/discovery.py     read-only discovery of the G27 and the UART (injectable /sys and /dev roots)
g27ui/logparse.py      tolerant ESP-IDF log parser + Telemetry aggregator
g27ui/uart.py          safe read-only tty open (raw 8N1, no HUPCL) + line splitter
g27ui/esp_reset.py     RTS pulse for "Reset ESP32" (the only code that touches DTR/RTS)
g27ui/udev.py          text of the suggested udev rules (never applied by this tool)
static/                index.html, style.css, app.js (vanilla JS, no build)
tests/                 unittest suite (fake /sys + /dev tree in fakefs.py) and smoke.py
```

Data flow: `WheelService.start()` runs two asyncio tasks, a **discovery loop** (every 1.5 s, every
0.5 s while waiting for the G27 to come back after a reset) and a **force watchdog** (every 0.1 s).
evdev and UART file descriptors are registered with the event loop (`loop.add_reader`), so input
events and log lines are processed as they arrive. Each WebSocket client gets its own sender task
that pushes a state frame about 30 times per second. The browser loads `/api/status` once, then
renders everything from the WebSocket stream and calls the REST endpoints for actions.

## Device discovery

Discovery is read-only (it lists directories, reads small sysfs files and checks `os.access()`), runs
every 1.5 s and survives unplug/replug:

1. `/sys/bus/hid/devices/0003:046D:C29B.*`: driver, `hidraw/`, `input/inputN/{eventM,jsK}`, the
   `hid-lg4ff` attributes (`range`, `combine_pedals`, `alternate_modes`, `autocenter`, `gain`,
   `spring_level`, `damper_level`, `friction_level`, `ffb_leds`, `peak_ffb_level`, `real_id`, if
   present), `leds/*::RPM1..5/brightness`, and the parent USB device (`busnum`, `devnum`, strings,
   `bcdDevice`, …). If several match, the one whose HID uniq is `G27-ESP32S3` wins.
2. Fallback: `/sys/class/input/event*/device/id/{vendor,product}` == `046d`/`c29b`.
3. Fallback: `/dev/input/by-id/usb-Logitech*G27_Racing_Wheel*` (`-event-joystick`, `-joystick`,
   `-hidraw`).
4. UART: an explicit `--uart`/`G27_UART` wins. Otherwise `/dev/serial/by-id/*` is searched for a
   `usb-1a86` (QinHeng, the CH343 bridge on the dev board) link first, then `usb-10c4` (Silicon
   Labs), then `usb-0403` (FTDI). The ESP32 native USB-JTAG/serial port (`303a:1001`, "Espressif")
   is **never** chosen automatically. It is only listed as `esp_jtag_ports`.

When the identity (HID device name, USB bus/devnum, event, hidraw and UART paths) changes, the old
evdev/hidraw descriptors are closed and reopened.

## Live telemetry sources

| Source | Path | Used for |
|---|---|---|
| **evdev** | `/dev/input/eventN` | Steering, pedals, D-pad (`ABS_HAT0X/Y`), all buttons and gears. Opened `O_RDWR` if writable (needed for FFB), else `O_RDONLY`. Axis ranges come from `EVIOCGABS`. |
| **js** | `/dev/input/jsN` | Only discovered and shown with its permissions. It is not read. |
| **sysfs** | `/sys/bus/hid/devices/0003:046D:C29B.*/…` | Current `range`, `combine_pedals` and other `hid-lg4ff` attributes, the RPM LED mask (from each LED's `brightness`), re-read on every discovery pass. Written for range/combine/LEDs when writable. |
| **hidraw** | `/dev/hidrawN` | Write-only (`O_WRONLY`), for FFB tests and as a fallback for range/LEDs/autocenter. Never read. Opened only when writable. |
| **UART** | CH343 bridge, `/dev/serial/by-id/usb-1a86…` | Firmware log at 115200 baud, parsed into telemetry: uptime, shifter X/Y + gear flags, button-controller state, wheel range, homing stages/result, FFB commands received, force slot evaluation, `>force_current:` samples, motor on/off, boot and reset detection. |

The steering angle is `centered × range / 2`. The range comes from sysfs `range`; if that cannot be
read it falls back to the last `Wheel range set to N degrees` log line, then to 900°.

The UART parser (`logparse.py`) expects ESP-IDF lines (`I (29611) TAG: message`). Two FreeRTOS tasks
can print at the same time, so lines can be interleaved. The parser uses strict per-message regexes
on the last header in a line and never raises. Unknown lines are kept in the log (2000-line ring
buffer) and counted as `unparsed`. A reset is detected from a `rst:0x…` boot line or from the
uptime `I (ms)` counter jumping back near zero.

## Force feedback: backends and safety

- **evdev** (`/dev/input/eventN`, usually already RW for the logged-in user through the session ACL):
  `EVIOCSFF`/`EVIOCRMFF`, `write(input_event)` for play/stop, `FF_GAIN`, `FF_AUTOCENTER`. `hid-lg4ff`
  only advertises **FF_CONSTANT, FF_GAIN, FF_AUTOCENTER**. Spring/damper/friction/periodic are still
  tried through `EVIOCSFF`, and the kernel's error (EINVAL) is shown if it rejects them.
- **hidraw** (`/dev/hidrawN`, `root`-only by default): raw 7-byte packets of the classic Logitech
  protocol (written as report ID 0 + 7 bytes, see [../docs/ffb-protocol.md](../docs/ffb-protocol.md)).
  Used for spring (hi-res `0x0b`), damper (`0x0c`), friction (`0x0e`), "sine" (trapezoid `0x06` with
  T1=T2=0, i.e. a triangle wave), as a fallback for range/LEDs/autocenter/constant, and for the raw
  command box.
- **Limits:** every magnitude is clamped to `max_force_pct` (default 60 %), including the force
  parameters of raw DOWNLOAD/DOWNLOAD_AND_PLAY packets. Autocenter is clamped to the same limit. The
  test defaults are 20–25 %.
- **Watchdog:** a constant force stops by itself after at most `constant_timeout_s` (3 s) and effects
  after at most `effect_timeout_s` (5 s); longer requested durations are cut to these limits. On evdev
  `replay.length` is also set, so the kernel stops the effect even if the server hangs. Raw packets
  that start a force are also covered by the watchdog (it sends a stop for their slots).
- **STOP ALL** (button, Esc, `POST /api/ffb/stop`, WebSocket `{"cmd":"stop"}`): stops and erases all
  evdev effects and sends `f3 00 00 00 00 00 00` (stop all slots) if hidraw is open.
- Everything is also stopped when a WebSocket client disconnects with forces active, on server
  shutdown (SIGINT/SIGTERM), before an ESP32 reset and on unplug. Closing the evdev fd makes the
  kernel erase its effects.
- Dangerous raw commands are **blocked** unless `allow_unsafe` is set ("permitir comandos
  bloqueados" in the UI): `SET_WATCHDOG` with a non-zero value (makes the device reset → homing),
  `RAW_MODE`, and the extended mode/identity commands `f8 01` (DFP mode), `f8 09` (device mode),
  `f8 0a` (revert identity), `f8 10` (G25 identity + USB detach) and `f8 11` (G25 identity).
- ⚠️ Changing the range while the wheel is beyond the new limit makes the firmware apply full end-stop
  force (`FfbController::update`).

## Runtime configuration and `config.json`

Configuration actions (`/api/range`, `/api/leds`, `/api/autocenter`, `/api/gain`,
`/api/combine_pedals`) change the device directly; the firmware does not persist them, and the range
returns to 900° on every power-up. Each action picks the best available backend and reports it in its
reply (`"via"` or `"backend"`):

| Action | Preferred | Fallback |
|---|---|---|
| Range (40–900°) | sysfs `range` | hidraw extended packet |
| RPM LEDs (5-bit mask, bit0 = RPM1) | sysfs `leds/*/brightness` | hidraw extended packet |
| Combine pedals | sysfs `combine_pedals` | none |
| Autocenter | evdev `FF_AUTOCENTER` | hidraw packets |
| Gain | evdev `FF_GAIN` | none |

There is no read-back for gain and autocenter, so the UI shows the last value it sent.

`config.json` (default `runtime-ui/config.json`, git-ignored) is written atomically (`.tmp` +
rename) when the axis mapping changes, and stores:

```json
{
  "axes":   {"steering": "ABS_X", "throttle": "ABS_Z", "brake": "ABS_RZ", "clutch": "ABS_Y"},
  "invert": {"steering": false, "throttle": true, "brake": true, "clutch": true},
  "max_force_pct": 60,
  "constant_timeout_s": 3.0,
  "effect_timeout_s": 5.0
}
```

You can edit `max_force_pct`, `constant_timeout_s` and `effect_timeout_s` by hand; they are read at
startup. `G27_MAX_FORCE_PCT` overrides `max_force_pct`.

## UART log reader (read-only)

The ESP32-S3 dev board uses DTR/RTS for its auto-reset circuit, and a reset re-runs homing. So the
reader (`g27ui/uart.py`) is built never to change those lines:

- it never uses pyserial (which toggles DTR/RTS on open/close by default) or `idf.py monitor`;
- the port is opened with `os.open(path, O_RDONLY | O_NOCTTY | O_NONBLOCK)`; termios is set to raw
  8N1, `CREAD | CLOCAL`, **without `HUPCL`** (closing does not drop DTR/RTS), 115200 baud, no
  `CRTSCTS`;
- the reader never calls a modem-line `ioctl` (`TIOCMSET/TIOCMBIS/TIOCMBIC`) and never writes a byte.
  The only exception is the explicit reset below;
- the fd stays open for the whole server lifetime. If **another process** opens the same tty (a
  flasher or a serial monitor, found by scanning `/proc/*/fd`), the server closes its own fd and
  **yields the port** (UART status `yielded`) so it never steals bytes. It reopens the port after the
  other process exits;
- note: on the first open after every previous open has closed, the kernel itself asserts DTR+RTS
  **together** (one control transfer on `cdc_acm`). Both lines changing at once does not trigger
  the auto-reset. With `HUPCL` cleared, later opens do not change the lines.

UART status values (`uart.status`): `open`, `yielded`, `no_permission`, `not_found`, `closed`, `error`.
After a close or error the server retries after 3–5 s.

## The "⟲ Reset ESP32" button

The **only** code path that changes the modem lines is the top-bar **⟲ Reset ESP32** button. It asks
for a browser `confirm()` (warning that the wheel will move), then sends `POST /api/reset-esp32` with
`{"confirm": true}`. The pulse lives in `g27ui/esp_reset.py` and is called only from
`WheelService.reset_esp32()`. Nothing else touches DTR/RTS: not discovery, not opening/closing the
port, not the WebSocket.

**Request guards** (`server.py`, `service.py`):

- The body must be exactly `{"confirm": true}` sent as `Content-Type: application/json`. Otherwise →
  **400** and nothing happens, so an accidental bare `POST` does nothing. Because a JSON content type
  is required, another web page can only send it after a CORS preflight, and the server never
  approves one.
- **409** if a reset is already in progress (an asyncio lock).
- **409** if the server was started with `--no-uart`.
- **404** if no UART port is found or the path no longer exists.
- **409** if the port is the native USB-JTAG port: it checks for `303a`/"Espressif" in the by-id name
  or the symlink target, and the USB `idVendor` in sysfs.
- **409** if another process has the port open (flasher/monitor).
- **403** if opening the port is not permitted.
- Before the pulse, every force is stopped and any running LED sweep is cancelled.

**The pulse** is the same sequence as esptool's "hard reset":

```
TIOCMGET
TIOCMSET  DTR=0, RTS=1     -> EN low (chip held in reset)
sleep 150 ms
TIOCMSET  DTR=0, RTS=0     -> EN high, boots normally
```

Each `TIOCMSET` sets both lines in one call. DTR stays deasserted the whole time, so IO0 is never
pulled low and the chip boots normally (`SPI_FAST_FLASH_BOOT`), not into ROM download/JTAG mode
(that would need DTR=1/RTS=0). RTS is released in a `finally`, even if the wait is cancelled.

**Which fd:** the pulse runs on a `dup()` of the reader's **read-only** fd. The kernel does not
require `FMODE_WRITE` for `TIOCMSET` (`tty_ioctl` → `tty_tiocmset`), and for the same reason
`tcsetattr` already works on that fd. The `dup` avoids racing the reader: if the reader closes its fd
mid-pulse, ours stays valid and the fd number is not reused. If the reader is not open, the port is
opened read-only (configured like the reader) just for the pulse. If a driver ever refuses the ioctl
on the read-only fd (EBADF/EPERM/EACCES), the pulse is redone on a second `O_RDWR` fd opened while
the port is already open. Because the port is already open, the driver's *activate* path does not
run again and the lines do not change.

**Reconnection tracking:** the CH343 bridge does not re-enumerate, so the UART reader keeps reading
and shows the boot log. The G27 (`046d:c29b`) disappears and comes back with a new `devnum`. While
waiting, discovery runs every 0.5 s and reopens evdev/hidraw by itself. The `esp_reset` state goes
`resetting` → `waiting` → `reconnected` (after a disconnect was seen or the identity changed) or
`timeout` (after 30 s), or `error` if the pulse failed. It is sent in every WebSocket frame and in
`/api/status`. The UI shows a toast while waiting and another one when the G27 reconnects, times out
or fails.

Example reply:

```json
{"ok": true, "port": "/dev/ttyACM1", "by_id": "/dev/serial/by-id/usb-1a86_...-if00",
 "fd": "dup(reader fd)", "method": "ioctl on read-only fd", "hold_ms": 150,
 "modem_before": 6, "modem_after": 0, "dtr": false, "rts": false,
 "waiting_reconnect": true, "reconnect_timeout_s": 30.0}
```

(`modem_before`/`modem_after` are the raw `TIOCMGET` bit masks; the values above are illustrative.)

From a shell, the equivalent is (this **resets the board and runs homing**):

```sh
curl -X POST -H 'Content-Type: application/json' -d '{"confirm": true}' http://127.0.0.1:8727/api/reset-esp32
```

## Permissions and the udev rule

By default `/dev/input/event*` and `js*` are RW for the logged-in user (session ACL), but
`/dev/hidraw*` is `crw------- root`, and the `hid-lg4ff` sysfs attributes (`range`,
`combine_pedals`, …) and `leds/*/brightness` are root-owned 0664/0644, i.e. **not writable** by the
user (EACCES). The dashboard shows this per path and disables what cannot be used. Error replies for
permission problems include the suggested rules in `udev_rules`.

udev's `MODE`/`GROUP`/`TAG+="uaccess"` **only apply to `/dev` nodes**, not to sysfs attribute files.
Those need `RUN+=` with `chmod`/`chgrp`. Also, the `hid-lg4ff` attributes are created while the
driver probes, after the `add` event, so that rule matches `ACTION=="bind"`.

The suggested rules come from `g27ui/udev.py` and are shown in the UI ("Regras udev sugeridas") and by
`GET /api/udev`. They are **never applied automatically**:

```udev
# Raw 7-byte Logitech FFB packets via /dev/hidraw* (uaccess = ACL for the logged-in user)
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c29b", MODE="0660", GROUP="input", TAG+="uaccess"
# hid-lg4ff sysfs attributes (range, combine_pedals, ...)
ACTION=="bind", SUBSYSTEM=="hid", DRIVER=="logitech", ENV{HID_ID}=="0003:0000046D:0000C29B", RUN+="/bin/sh -c 'cd /sys%p && chmod 0666 range combine_pedals alternate_modes autocenter gain 2>/dev/null; true'"
# RPM LEDs: led-class devices created by hid-lg4ff (one per LED)
ACTION=="add", SUBSYSTEM=="leds", KERNEL=="0003:046D:C29B.*::RPM*", RUN+="/bin/chmod 0666 /sys%p/brightness"
```

**File name:** `udev.py`, the generated header comment and the UI hint all say
`/etc/udev/rules.d/99-g27-esp32.rules`. On the development machine the rule is installed as
**`/etc/udev/rules.d/70-g27-esp32.rules`** (its content is exactly the `GET /api/udev` output, header
comment included). Use the **`70-`** prefix: `TAG+="uaccess"` only takes effect if it is set before
systemd's `73-seat-late.rules` turns the tag into a user ACL. With `99-`, the hidraw ACL is not
applied (`MODE`/`GROUP` still are). See [../docs/usage.md](../docs/usage.md#udev-rule-non-root-access-to-hidraw-sysfs-and-leds).

Install and apply **without replugging** (replugging power-cycles the ESP32 and runs homing):

```sh
curl -s http://127.0.0.1:8727/api/udev > 70-g27-esp32.rules    # or copy it from the UI
sudo install -m 0644 70-g27-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add  --subsystem-match=hidraw
sudo udevadm trigger --action=bind --subsystem-match=hid
sudo udevadm trigger --action=add  --subsystem-match=leds
```

Stricter alternative for sysfs: replace `chmod 0666 FILES` with `chgrp input FILES && chmod 0664 FILES`
and add your user to the `input` group. The rules match PID `c29b` only; after an identity switch to
another PID they no longer apply.

## HTTP API

All responses are JSON except `/` and `/api/udev`. Errors look like
`{"ok": false, "error": "...", "udev_rules": "..."}` (`udev_rules` only for permission problems).
Status codes: **400** invalid parameter or invalid JSON, **403**/**404** (reset only, see above),
**409** missing permission/capability or unavailable, **500** I/O error. Error messages are in
Portuguese.

| Method | Path | Body / query | Notes |
|---|---|---|---|
| GET | `/` | | the UI (`static/index.html`) |
| GET | `/static/…` | | JS/CSS |
| GET | `/api/status` | | everything: `server`, `live`, `sysfs`, `telemetry`, `uart`, `esp_reset`, `ffb`, `capabilities`, `config`, `devices`, `buttons_meta`, `range_presets` |
| GET | `/api/state` | | compact live state: `live`, `shifter`, active `ffb` |
| GET | `/api/devices` | | paths, by-id links, permissions, USB/HID/evdev info, UART info, `esp_jtag_ports`, errors, udev rules |
| GET | `/api/telemetry` | | aggregated firmware telemetry from the UART log |
| GET | `/api/uart/log` | `?n=300&filter=text&since=seq` | last `n` (1–2000) log lines, optional case-insensitive filter, lines with `seq > since` |
| GET | `/api/udev` | | suggested udev rules (`text/plain`) |
| GET | `/api/config` | | `config`, `capabilities`, `sysfs`, `ffb` |
| POST | `/api/range` | `{"degrees": 540}` | clamped to 40–900; sysfs, else hidraw |
| POST | `/api/combine_pedals` | `{"enabled": true}` | sysfs only |
| POST | `/api/leds` | `{"mask": 31}` | 5-bit mask, bit0 = RPM1 |
| POST | `/api/leds/sweep` | `{"step_s": 0.1, "cycles": 2}` | step 0.03–1 s, 1–10 cycles; restores the previous mask |
| POST | `/api/autocenter` | `{"strength": 20}` | percent, clamped to `max_force_pct` |
| POST | `/api/gain` | `{"gain": 80}` | percent 0–100, evdev only |
| POST | `/api/ffb/constant` | `{"level": -25, "duration_s": 3}` | signed percent (sign = direction); `0` stops |
| POST | `/api/ffb/effect` | `{"type": "spring\|damper\|friction\|sine", "strength": 25, "duration_s": 3, "period_ms": 200, "deadband": 2, "hires": true}` | all but `type` optional |
| POST | `/api/ffb/stop` | `{}` | stop everything |
| POST | `/api/ffb/raw` | `{"hex": "11 08 90 80 00 00 00", "allow_unsafe": false, "duration_s": 3}` | exactly 7 bytes; force params clamped; blocked commands → 400 |
| POST | `/api/config/mapping` | `{"axes": {"throttle": "ABS_Z"}, "invert": {"throttle": true}}` | roles `steering/throttle/brake/clutch`; saved to `config.json` |
| POST | `/api/reset-esp32` | `{"confirm": true}` as `application/json` | hardware reset via UART RTS, see [above](#the--reset-esp32-button) |
| WS | `/ws` | | state stream, see below |

Example:

```sh
curl -s http://127.0.0.1:8727/api/state | python3 -m json.tool
curl -s -X POST -H 'Content-Type: application/json' -d '{"mask": 31}' http://127.0.0.1:8727/api/leds
curl -s -X POST -H 'Content-Type: application/json' -d '{}' http://127.0.0.1:8727/api/ffb/stop
```

## WebSocket `/ws`

The server sends one JSON text frame about every 1/30 s (heartbeat 5 s):

```json
{
  "type": "state",
  "live":      {"t": 0, "connected": true, "range": 900, "steering": {"axis": "ABS_X", "raw": 8191, "value": 0.5, "centered": 0.0, "angle_deg": 0.0},
                "pedals": {"throttle": {}, "brake": {}, "clutch": {}}, "hat": {"x": 0, "y": 0},
                "buttons": {"B1": 0}, "shifter_down": 0, "gear": "N", "events": 0},
  "ffb":       {"max_force_pct": 60, "active": {}, "gain_pct": null, "autocenter_pct": null, "history": []},
  "uart":      {"status": "open", "path": "/dev/ttyACM1", "by_id": "...", "bytes": 0, "last_line_age_s": 0.9},
  "esp_reset": null,
  "log":       [{"seq": 1, "t": 0, "line": "I (1234) TAG: ...", "type": "shifter"}]
}
```

(Values abbreviated.) `log` is present only when there are new UART lines (at most 300 per frame;
the first frame includes up to the last 200 lines). Every 10th frame also carries `telemetry`,
`sysfs` and `capabilities`; every 60th frame also carries `devices`. `esp_reset` is `null` until a
reset is requested.

Client → server: `{"cmd": "stop"}` stops all forces and is answered with
`{"type": "ack", "cmd": "stop", "result": {...}}`. Other messages are ignored. When a client
disconnects while forces are active, all forces are stopped. The browser reconnects automatically
after 1.5 s.

## Tests

The unit tests use only the standard library `unittest` plus aiohttp's test client. They run against
a fake `/sys` + `/dev` tree (`tests/fakefs.py`) and patch every modem-line ioctl and sleep, so they
**never open the real serial port, never touch DTR/RTS and never send forces**:

```sh
cd runtime-ui
python3 -m unittest -v        # 86 tests
```

| File | Covers |
|---|---|
| `tests/test_discovery.py` | discovery against the fake tree, `/sys/class/input` and by-id fallbacks, UART preference/override, never picking the USB-JTAG port, replug identity, permissions |
| `tests/test_esp_reset.py` | the RTS pulse sequence and its `finally`, read-only fd / `O_RDWR` fallback, `confirm` JSON requirement, JTAG / busy port / concurrent / no-port / `--no-uart` refusals, reconnection tracking and timeout, and static checks that modem-line ioctls exist only in `esp_reset.py` and that the reset is reachable only from the POST endpoint |
| `tests/test_forces.py` | clamping, watchdog, stop-all, evdev → hidraw fallback, raw blocking, read-only evdev |
| `tests/test_logparse.py` | ESP-IDF log parsing and telemetry aggregation |
| `tests/test_packets.py` | Logitech packets, `ff_effect` packing, raw-packet blocking/clamping |
| `tests/test_server.py` | REST routes, 409 + `udev_rules` errors, bad input, mapping persistence and the WebSocket stream through `aiohttp.test_utils` |

`tests/smoke.py` is separate: a **smoke test against an already running server** (default
`http://127.0.0.1:8727`). It only makes GET requests and reads one WebSocket frame. It never sends
forces, never calls the reset endpoint and never opens the serial port itself:

```sh
python3 tests/smoke.py                                     # basic checks
python3 tests/smoke.py --url http://127.0.0.1:9000         # other server
python3 tests/smoke.py --require-device                    # also require live evdev axes, readable
                                                           # sysfs range, parsed UART telemetry
                                                           # and no ESP32 reset seen
```
