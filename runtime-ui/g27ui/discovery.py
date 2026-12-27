"""Discovery of the emulated G27 (046d:c29b) and its UART log port.

All filesystem roots are injectable (``sys_root`` / ``dev_root``) so the logic
can be unit-tested against a fake tree. Discovery is read-only: it only lists
directories, reads small sysfs attribute files and checks os.access().
"""
from __future__ import annotations

import glob
import os
import stat

VENDOR = "046d"
PRODUCT = "c29b"
HID_PREFIX = "0003:046D:C29B."
# USB-UART bridges that are acceptable as the log port (QinHeng first).
UART_VENDOR_PREFERENCE = ("1a86", "10c4", "0403")
# ESP32 native USB-JTAG serial: never used automatically (see README).
ESP_JTAG_VID = "303a"

SYSFS_ATTRS = ("range", "combine_pedals", "alternate_modes", "autocenter", "gain",
               "spring_level", "damper_level", "friction_level", "ffb_leds",
               "peak_ffb_level", "real_id")


def _read(path: str) -> str | None:
    try:
        with open(path, "r", errors="replace") as fh:
            return fh.read().strip()
    except OSError:
        return None


def perms(path: str) -> dict:
    """Permission report for a path (device node or sysfs attribute)."""
    info = {"path": path, "exists": os.path.exists(path),
            "readable": False, "writable": False}
    if not info["exists"]:
        return info
    info["readable"] = os.access(path, os.R_OK)
    info["writable"] = os.access(path, os.W_OK)
    try:
        st = os.stat(path)
        info["mode"] = stat.filemode(st.st_mode)
        info["uid"] = st.st_uid
        info["gid"] = st.st_gid
        try:
            import grp
            import pwd
            info["owner"] = pwd.getpwuid(st.st_uid).pw_name
            info["group"] = grp.getgrgid(st.st_gid).gr_name
        except (KeyError, ImportError):
            pass
    except OSError:
        pass
    return info


def _usb_parent(path: str) -> str | None:
    """Walk up a sysfs device path until a USB device (with idVendor) is found."""
    cur = os.path.realpath(path)
    for _ in range(12):
        if os.path.isfile(os.path.join(cur, "idVendor")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return None


def usb_info(usb_dir: str | None) -> dict | None:
    if not usb_dir:
        return None
    info = {"sysfs": usb_dir, "port": os.path.basename(usb_dir)}
    for key in ("idVendor", "idProduct", "busnum", "devnum", "manufacturer",
                "product", "serial", "speed", "bcdDevice"):
        info[key] = _read(os.path.join(usb_dir, key))
    return info


def find_hid_devices(sys_root: str = "/sys") -> list[dict]:
    """Find hid devices for 046d:c29b with their hidraw/input/sysfs children."""
    out = []
    for hid in sorted(glob.glob(os.path.join(sys_root, "bus/hid/devices", HID_PREFIX + "*"))):
        name = os.path.basename(hid)
        driver_link = os.path.join(hid, "driver")
        driver = os.path.basename(os.path.realpath(driver_link)) if os.path.exists(driver_link) else None
        uevent = {}
        for line in (_read(os.path.join(hid, "uevent")) or "").splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                uevent[k] = v
        hidraw = sorted(os.listdir(os.path.join(hid, "hidraw"))) if os.path.isdir(os.path.join(hid, "hidraw")) else []
        inputs = []
        for inp in sorted(glob.glob(os.path.join(hid, "input", "input*"))):
            children = os.listdir(inp)
            inputs.append({
                "input": os.path.basename(inp),
                "events": sorted(c for c in children if c.startswith("event")),
                "js": sorted(c for c in children if c.startswith("js")),
                "name": _read(os.path.join(inp, "name")),
            })
        attrs = {}
        for attr in SYSFS_ATTRS:
            p = os.path.join(hid, attr)
            if os.path.exists(p):
                attrs[attr] = {"value": _read(p), **perms(p)}
        leds = []
        for led in sorted(glob.glob(os.path.join(hid, "leds", "*"))):
            b = os.path.join(led, "brightness")
            leds.append({"name": os.path.basename(led),
                         "brightness": _read(b),
                         "max_brightness": _read(os.path.join(led, "max_brightness")),
                         **perms(b)})
        out.append({
            "name": name, "sysfs": hid, "driver": driver, "uevent": uevent,
            "uniq": uevent.get("HID_UNIQ"), "hidraw": hidraw, "inputs": inputs,
            "attrs": attrs, "leds": leds,
            "usb": usb_info(_usb_parent(hid)),
        })
    return out


def scan_input_class(sys_root: str = "/sys") -> list[dict]:
    """Fallback scan of /sys/class/input/event* by vendor/product id."""
    found = []
    for ev in sorted(glob.glob(os.path.join(sys_root, "class/input/event*"))):
        dev = os.path.join(ev, "device")
        vendor = _read(os.path.join(dev, "id/vendor"))
        product = _read(os.path.join(dev, "id/product"))
        if (vendor or "").lower() == VENDOR and (product or "").lower() == PRODUCT:
            js = sorted(c for c in (os.listdir(dev) if os.path.isdir(dev) else []) if c.startswith("js"))
            found.append({"event": os.path.basename(ev), "js": js,
                          "name": _read(os.path.join(dev, "name"))})
    return found


def by_id_links(dev_root: str = "/dev") -> dict:
    out = {"event": [], "js": [], "hidraw": []}
    base = os.path.join(dev_root, "input/by-id")
    for link in sorted(glob.glob(os.path.join(base, "usb-Logitech*G27_Racing_Wheel*"))):
        target = os.path.realpath(link)
        if link.endswith("-event-joystick"):
            out["event"].append((link, target))
        elif link.endswith("-joystick"):
            out["js"].append((link, target))
        elif link.endswith("-hidraw"):
            out["hidraw"].append((link, target))
    return out


def tty_usb_ids(tty_path: str, sys_root: str = "/sys") -> tuple[str | None, str | None]:
    """(idVendor, idProduct) of the USB device behind a tty node, if known."""
    name = os.path.basename(os.path.realpath(tty_path))
    dev = os.path.join(sys_root, "class/tty", name, "device")
    usb = _usb_parent(dev) if os.path.exists(dev) else None
    if not usb:
        return None, None
    return _read(os.path.join(usb, "idVendor")), _read(os.path.join(usb, "idProduct"))


def is_esp_jtag(tty_path: str, by_id: str | None = None, sys_root: str = "/sys",
                dev_root: str = "/dev") -> bool:
    """True if the tty is (or might be) the ESP32 native USB-JTAG/serial port."""
    real = os.path.realpath(tty_path)
    names = [os.path.basename(tty_path)] + ([os.path.basename(by_id)] if by_id else [])
    if any("Espressif" in n or f"usb-{ESP_JTAG_VID}" in n for n in names):
        return True
    for link in glob.glob(os.path.join(dev_root, "serial/by-id/*")):
        base = os.path.basename(link)
        if ("Espressif" in base or f"usb-{ESP_JTAG_VID}" in base) and os.path.realpath(link) == real:
            return True
    vid, _ = tty_usb_ids(real, sys_root)
    return (vid or "").lower() == ESP_JTAG_VID


def find_uart(dev_root: str = "/dev", override: str | None = None) -> dict | None:
    """Pick the UART log port. Preference: explicit override > 1a86 (QinHeng)
    > other USB-UART bridges. The ESP32 USB-JTAG port is never auto-selected."""
    if override:
        return {"by_id": override if "/by-id/" in override else None,
                "path": os.path.realpath(override), "source": "override"}
    links = sorted(glob.glob(os.path.join(dev_root, "serial/by-id/*")))
    for vid in UART_VENDOR_PREFERENCE:
        for link in links:
            if f"usb-{vid}" in os.path.basename(link) or (vid == "1a86" and "QinHeng" in link):
                return {"by_id": link, "path": os.path.realpath(link), "source": f"by-id:{vid}"}
    return None


def discover(sys_root: str = "/sys", dev_root: str = "/dev",
             uart_override: str | None = None) -> dict:
    """Full discovery snapshot (pure data, JSON-serialisable)."""
    hids = find_hid_devices(sys_root)
    # Prefer the device with our firmware serial, then any 046d:c29b.
    hids.sort(key=lambda h: (h.get("uniq") != "G27-ESP32S3", h["name"]))
    hid = hids[0] if hids else None
    links = by_id_links(dev_root)

    event = js = hidraw = None
    if hid:
        for inp in hid["inputs"]:
            if inp["events"] and not event:
                event = os.path.join(dev_root, "input", inp["events"][0])
            if inp["js"] and not js:
                js = os.path.join(dev_root, "input", inp["js"][0])
        if hid["hidraw"]:
            hidraw = os.path.join(dev_root, hid["hidraw"][0])
    if not event:
        scanned = scan_input_class(sys_root)
        if scanned:
            event = os.path.join(dev_root, "input", scanned[0]["event"])
            if scanned[0]["js"] and not js:
                js = os.path.join(dev_root, "input", scanned[0]["js"][0])
    if not event and links["event"]:
        event = links["event"][0][1]
    if not js and links["js"]:
        js = links["js"][0][1]
    if not hidraw and links["hidraw"]:
        hidraw = links["hidraw"][0][1]

    uart = find_uart(dev_root, uart_override)
    jtag = [l for l in sorted(glob.glob(os.path.join(dev_root, "serial/by-id/*")))
            if "Espressif" in l or f"usb-{ESP_JTAG_VID}" in l]

    return {
        "connected": bool(hid or event),
        "hid": hid,
        "hid_count": len(hids),
        "paths": {"event": event, "js": js, "hidraw": hidraw,
                  "sysfs": hid["sysfs"] if hid else None,
                  "uart": uart["path"] if uart else None},
        "by_id": {k: [l for l, _ in v] for k, v in links.items()},
        "permissions": {
            "event": perms(event) if event else None,
            "js": perms(js) if js else None,
            "hidraw": perms(hidraw) if hidraw else None,
            "uart": perms(uart["path"]) if uart else None,
        },
        "uart": uart,
        "esp_jtag_ports": jtag,
    }


def identity(snapshot: dict) -> tuple:
    """Key that changes when the device set changes (used to detect replug)."""
    hid = snapshot.get("hid") or {}
    usb = hid.get("usb") or {}
    p = snapshot.get("paths", {})
    return (hid.get("name"), usb.get("busnum"), usb.get("devnum"),
            p.get("event"), p.get("hidraw"), p.get("uart"))
