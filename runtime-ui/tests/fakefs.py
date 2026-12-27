"""Builds a fake /sys + /dev tree for discovery tests (regular files, no devices)."""
import os


def _w(path, text=""):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as fh:
        fh.write(text)


def build(root, *, with_wheel=True, uart_vendors=("1a86",), jtag=True, hid_num="0008",
          event="event20", js="js1", hidraw="hidraw5", devnum="23"):
    sys_root = os.path.join(root, "sys")
    dev_root = os.path.join(root, "dev")
    os.makedirs(os.path.join(sys_root, "bus/hid/devices"), exist_ok=True)
    os.makedirs(os.path.join(sys_root, "class/input"), exist_ok=True)
    os.makedirs(os.path.join(dev_root, "input/by-id"), exist_ok=True)
    os.makedirs(os.path.join(dev_root, "serial/by-id"), exist_ok=True)
    if with_wheel:
        usb = os.path.join(sys_root, "devices/usb5/5-4.4.4")
        for k, v in {"idVendor": "046d", "idProduct": "c29b", "busnum": "5", "devnum": devnum,
                     "product": "G27 Racing Wheel", "serial": "G27-ESP32S3", "speed": "12"}.items():
            _w(os.path.join(usb, k), v + "\n")
        name = f"0003:046D:C29B.{hid_num}"
        hid = os.path.join(usb, "5-4.4.4:1.0", name)
        os.makedirs(os.path.join(hid, "hidraw", hidraw))
        inp = os.path.join(hid, "input", "input25")
        os.makedirs(os.path.join(inp, event))
        os.makedirs(os.path.join(inp, js))
        _w(os.path.join(inp, "name"), "Logitech, Inc. G27 Racing Wheel\n")
        _w(os.path.join(hid, "uevent"), "DRIVER=logitech\nHID_ID=0003:0000046D:0000C29B\n"
                                         "HID_NAME=Logitech, Inc. G27 Racing Wheel\nHID_UNIQ=G27-ESP32S3\n")
        _w(os.path.join(hid, "range"), "900\n")
        _w(os.path.join(hid, "combine_pedals"), "0\n")
        for i in range(1, 6):
            _w(os.path.join(hid, "leds", f"{name}::RPM{i}", "brightness"), "1\n" if i == 2 else "0\n")
            _w(os.path.join(hid, "leds", f"{name}::RPM{i}", "max_brightness"), "1\n")
        drv = os.path.join(sys_root, "bus/hid/drivers/logitech")
        os.makedirs(drv, exist_ok=True)
        os.symlink(drv, os.path.join(hid, "driver"))
        os.symlink(hid, os.path.join(sys_root, "bus/hid/devices", name))
        # /sys/class/input/eventN/device -> input dir
        os.makedirs(os.path.join(sys_root, "class/input", event))
        os.symlink(inp, os.path.join(sys_root, "class/input", event, "device"))
        _w(os.path.join(inp, "id/vendor"), "046d\n")
        _w(os.path.join(inp, "id/product"), "c29b\n")
        for node in (f"input/{event}", f"input/{js}", hidraw):
            _w(os.path.join(dev_root, node))
        base = "usb-Logitech__Inc._G27_Racing_Wheel_G27-ESP32S3"
        os.symlink(f"../{event}", os.path.join(dev_root, "input/by-id", base + "-event-joystick"))
        os.symlink(f"../{js}", os.path.join(dev_root, "input/by-id", base + "-joystick"))
        os.symlink(f"../../{hidraw}", os.path.join(dev_root, "input/by-id", base + "-hidraw"))
    n = 0
    if jtag:
        _w(os.path.join(dev_root, "ttyACM0"))
        os.symlink("../../ttyACM0", os.path.join(
            dev_root, "serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_64:E8-if00"))
    for vid in uart_vendors:
        n += 1
        tty = f"ttyACM{n + 1}"
        _w(os.path.join(dev_root, tty))
        os.symlink(f"../../{tty}", os.path.join(dev_root, f"serial/by-id/usb-{vid}_USB_Serial_{n}-if00"))
    return sys_root, dev_root
