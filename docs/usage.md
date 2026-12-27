# Build, flash and use

## Build

Requirements: [PlatformIO Core](https://platformio.org/) (CLI or the VS Code extension). PlatformIO
downloads the ESP-IDF toolchain (`platform = espressif32`, `framework = espidf`). The IDF component
manager fetches `esp_tinyusb` / `tinyusb` into `managed_components/`.

```sh
pio run                      # build (environment esp32-s3-devkitm-1)
```

CI (`.github/workflows/build.yml`) runs the same `pio run` on every push.

Configuration lives in:

* `platformio.ini`: board `esp32-s3-devkitm-1`, upload/monitor port, 115200 baud.
* `sdkconfig.defaults`: TinyUSB HID only (CDC/MSC/MIDI/custom off, `CONFIG_TINYUSB_HID_COUNT=1`),
  `CONFIG_FREERTOS_HZ=1000`.
* `sdkconfig.esp32-s3-devkitm-1`: the full generated sdkconfig (console on UART0 at 115200, 2 MB
  flash, log level INFO).

## Flash

Flashing goes through the dev board's **USB-UART bridge** (CH343, `1a86:55d3` here). The native USB
port runs the G27 HID device and has no CDC/serial interface.

```sh
pio run -t upload            # build + flash via upload_port
pio device monitor           # UART0 logs, 115200 baud (monitor_port)
```

`platformio.ini` sets `upload_port = monitor_port = /dev/ttyACM1`. The CH343 uses the `cdc_acm` driver,
so it appears as `/dev/ttyACM*`. The number depends on the machine and on what else is plugged in.
Override it when needed:

```sh
pio run -t upload --upload-port /dev/ttyACM0
pio device monitor --port /dev/serial/by-id/usb-1a86_...   # stable by-id path
```

> ⚠️ Flashing ends with a reset. The reset re-runs **homing**, which drives the wheel to both end stops.
> Opening a serial monitor that toggles DTR/RTS can also reset the board. Keep hands off the rim.

After flashing, unplug the UART cable for normal use and keep only the native USB cable. See
[troubleshooting](troubleshooting.md#the-wheel-shows-up-as-303a1001-instead-of-046dc29b) for why.

## Linux

The kernel's `hid-logitech` driver (`hid-lg4ff`) binds to `046d:c29b` as it would to a real G27. It
provides:

* an evdev/joystick device with `FF_CONSTANT`, `FF_GAIN` and `FF_AUTOCENTER`,
* sysfs attributes under `/sys/bus/hid/devices/0003:046D:C29B.*/` (`range`, `combine_pedals`, …),
* RPM LED-class devices `…::RPM1` … `…::RPM5`,
* the raw `/dev/hidraw*` node (7-byte Logitech packets, see [ffb-protocol.md](ffb-protocol.md)).

Example (with the udev rule below, or as root):

```sh
cat  /sys/bus/hid/devices/0003:046D:C29B.*/range          # current range
echo 900 > /sys/bus/hid/devices/0003:046D:C29B.*/range    # set 900°
```

### udev rule (non-root access to hidraw, sysfs and LEDs)

By default `/dev/hidraw*` is `root`-only, and the `hid-lg4ff` sysfs attributes and LED `brightness`
files cannot be written by the user. The rule installed on the development machine is
**`/etc/udev/rules.d/70-g27-esp32.rules`**:

```udev
# /etc/udev/rules.d/99-g27-esp32.rules
# Raw 7-byte Logitech FFB packets via /dev/hidraw* (uaccess = ACL for the logged-in user)
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c29b", MODE="0660", GROUP="input", TAG+="uaccess"
# hid-lg4ff sysfs attributes (range, combine_pedals, ...).
# MODE/GROUP/TAG only apply to /dev nodes, NOT to sysfs attribute files, so they
# are chmod-ed with RUN. The attributes are created while the driver probes,
# i.e. after the "add" uevent, so match the "bind" uevent of the hid device.
ACTION=="bind", SUBSYSTEM=="hid", DRIVER=="logitech", ENV{HID_ID}=="0003:0000046D:0000C29B", RUN+="/bin/sh -c 'cd /sys%p && chmod 0666 range combine_pedals alternate_modes autocenter gain 2>/dev/null; true'"
# RPM LEDs: led-class devices created by hid-lg4ff (one per LED)
ACTION=="add", SUBSYSTEM=="leds", KERNEL=="0003:046D:C29B.*::RPM*", RUN+="/bin/chmod 0666 /sys%p/brightness"
# Apply WITHOUT replugging (replug = ESP32 power-cycle = wheel homing!):
#   sudo udevadm control --reload-rules
#   sudo udevadm trigger --action=add  --subsystem-match=hidraw
#   sudo udevadm trigger --action=bind --subsystem-match=hid
#   sudo udevadm trigger --action=add  --subsystem-match=leds
# Stricter alternative for sysfs: replace 'chmod 0666' by
#   'chgrp input FILES && chmod 0664 FILES' and add your user to group input.
```

Notes:

* The file's own header comment, the dashboard's suggested rule (`runtime-ui/g27ui/udev.py`) and its UI
  hint call it **`99-g27-esp32.rules`**, but the installed file is named **`70-`**. Its content is exactly
  the dashboard's `GET /api/udev` output, header comment included. Keep the `70-` prefix:
  `TAG+="uaccess"` only takes effect if the rule runs **before** systemd's `73-seat-late.rules`, which turns the tag into a user ACL. With a
  `99-` prefix the hidraw ACL would not be applied (`MODE`/`GROUP` would still apply).
* What each line does:
  1. `/dev/hidraw*` for `046d:c29b`: mode 0660, group `input`, plus an ACL for the logged-in user.
  2. When `hid-lg4ff` binds (`ACTION=="bind"`, because the attributes are created during probe, after
     `add`): `chmod 0666` the `range`, `combine_pedals`, `alternate_modes`, `autocenter` and `gain`
     attributes. Missing ones are silently skipped.
  3. Each RPM LED device: `chmod 0666 brightness`.
* The rules match only PID `c29b`. If the host switches the wheel into a compatibility identity
  (different PID), they no longer match.

Save the rule above as `70-g27-esp32.rules`, then install and apply it **without replugging**.
Replugging power-cycles the ESP32-S3, and that runs homing:

```sh
sudo install -m 0644 70-g27-esp32.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add  --subsystem-match=hidraw
sudo udevadm trigger --action=bind --subsystem-match=hid
sudo udevadm trigger --action=add  --subsystem-match=leds
```

### Companion dashboard: runtime-ui

The [`runtime-ui/`](../runtime-ui/) folder of this repo holds a local web dashboard for this firmware,
served at **<http://localhost:8727>**. It needs Linux, Python 3 and `aiohttp`:

```sh
cd runtime-ui
./run.sh                        # http://127.0.0.1:8727
./run.sh --no-uart              # do not open the UART
G27_MAX_FORCE_PCT=40 ./run.sh   # force safety limit (default 60 %)
python3 -m unittest             # unit tests (fake /sys and /dev, no hardware access)
```

* **Live telemetry**: wheel angle, pedals, gear and the raw shifter X/Y over the firmware's detection
  zones, D-pad and buttons. Inputs come from evdev, settings from the `hid-lg4ff` sysfs attributes,
  and the dashboard tails the UART log (read-only) for firmware telemetry and reset detection.
* **Configuration**: range (200/360/540/720/900 presets), RPM LEDs, autocenter, gain, combine pedals,
  axis mapping.
* **FFB tests**: a STOP ALL button (and the Esc key), constant force, and spring/damper/friction/"sine"
  tests at low default strengths, plus raw 7-byte packets. Every force is clamped (60 % by default) and
  auto-stops after 3–5 s. Dangerous commands (watchdog, raw mode, identity switch/detach) are blocked
  unless explicitly allowed.
* **"⟲ Reset ESP32" button**: asks for confirmation, then does a hardware reset through the UART bridge,
  using the same sequence as esptool's hard reset: DTR=0 with RTS=1 for 150 ms, then DTR=0/RTS=0. DTR
  stays deasserted, so GPIO0 is never pulled low and the chip boots normally rather than into ROM
  download mode. The reset runs **homing**, so the wheel moves. Nothing else in the UI touches
  DTR/RTS. The UART is opened read-only without `HUPCL`.

The UI never auto-selects the ESP32-S3 USB-JTAG port (`303a:1001`) and refuses to reset through it.
[runtime-ui/README.md](../runtime-ui/README.md) documents it in full, including the REST/WebSocket
API, the reset safety guards and the tests.

## Windows

The device enumerates as a genuine G27 (VID/PID, `bcdDevice` 0x1238 and strings all match), so the
Logitech software and games treat it as one.

* ⚠️ **Set "Degrees of Rotation" to 900 in Logitech Profiler.** Profiler may set the range to
  **200°** instead of 900°, which makes the steering extremely sensitive and stops the wheel at ±100°.
  See [troubleshooting](troubleshooting.md#steering-is-extremely-sensitive-on-windows).
* The firmware does not persist the range. It restarts at 900° on every power-up, and the host
  software sets its own value when it starts.

### Testing in a Windows VM (`utils/`)

The scripts in `utils/` pass the wheel through to a libvirt VM named **`win10`**:

```sh
utils/add_devices_to_vm.sh      # attach 046d:c29b (and 1ea7:0066) to the VM
utils/remove_devices_from_vm.sh # detach 046d:c29b
```

* They look up the bus and device numbers with `lsusb` and call **`/opt/usb-libvirt-hotplug.sh win10`**
  with `ACTION=add/remove`, `BUSNUM`, `DEVNUM`, `DEVTYPE=usb_device` and `SUBSYSTEM=usb`. That helper
  script is **not part of this repo** and must be installed separately. Run with enough privileges for
  libvirt.
* `add_devices_to_vm.sh` also attaches a second device, `1ea7:0066`. The repo does not document what
  that device is; adjust the `devices=(…)` list for your setup.
* The lookup matches `046d:c29b` only. After a reset, an identity switch or a replug the device gets a
  new device number (or PID), so run the script again.
