"""udev rule suggestions (shown in the UI / README, never applied by this tool)."""

RULES_FILE = "/etc/udev/rules.d/99-g27-esp32.rules"

HIDRAW_RULE = (
    '# Raw 7-byte Logitech FFB packets via /dev/hidraw* (uaccess = ACL for the logged-in user)\n'
    'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="c29b", '
    'MODE="0660", GROUP="input", TAG+="uaccess"\n'
)

SYSFS_RULE = (
    '# hid-lg4ff sysfs attributes (range, combine_pedals, ...).\n'
    '# MODE/GROUP/TAG only apply to /dev nodes, NOT to sysfs attribute files, so they\n'
    '# are chmod-ed with RUN. The attributes are created while the driver probes,\n'
    '# i.e. after the "add" uevent, so match the "bind" uevent of the hid device.\n'
    'ACTION=="bind", SUBSYSTEM=="hid", DRIVER=="logitech", '
    'ENV{HID_ID}=="0003:0000046D:0000C29B", '
    'RUN+="/bin/sh -c \'cd /sys%p && chmod 0666 range combine_pedals alternate_modes '
    'autocenter gain 2>/dev/null; true\'"\n'
)

LEDS_RULE = (
    '# RPM LEDs: led-class devices created by hid-lg4ff (one per LED)\n'
    'ACTION=="add", SUBSYSTEM=="leds", KERNEL=="0003:046D:C29B.*::RPM*", '
    'RUN+="/bin/chmod 0666 /sys%p/brightness"\n'
)

APPLY_HINT = (
    "# Apply WITHOUT replugging (replug = ESP32 power-cycle = wheel homing!):\n"
    "#   sudo udevadm control --reload-rules\n"
    "#   sudo udevadm trigger --action=add  --subsystem-match=hidraw\n"
    "#   sudo udevadm trigger --action=bind --subsystem-match=hid\n"
    "#   sudo udevadm trigger --action=add  --subsystem-match=leds\n"
    "# Stricter alternative for sysfs: replace 'chmod 0666' by\n"
    "#   'chgrp input FILES && chmod 0664 FILES' and add your user to group input.\n"
)


def all_rules() -> str:
    return f"# {RULES_FILE}\n" + HIDRAW_RULE + SYSFS_RULE + LEDS_RULE + APPLY_HINT
