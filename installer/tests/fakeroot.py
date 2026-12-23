"""Fake machines for the installer tests: a K1 Max with Simple AF + Kalico
and a Raspberry Pi with mainline Klipper, each a directory tree that the
installer sees as / (--root)."""
import os

K1_PRINTER_CFG = """\
[include client.cfg]
[include start_end.cfg]
[include tuning.cfg]

[printer]
kinematics: corexy
max_velocity: 800

[stepper_x]
position_min: -2
position_max: 306.5

[stepper_y]
position_min: -2
position_max: 306

[extruder]
nozzle_diameter: 0.400

[probe]
pin: !nozzle_mcu:PA9

[virtual_sdcard]
path: /usr/data/printer_data/gcodes

#*# <---------------------- SAVE_CONFIG ---------------------->
#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.
#*#
#*# [probe]
#*# z_offset = 0.0
"""

K1_FILES = {
    "usr/data/printer_data/config/printer.cfg": K1_PRINTER_CFG,
    "usr/data/printer_data/config/client.cfg": "[gcode_macro PAUSE]\ngcode:\n",
    "usr/data/printer_data/config/start_end.cfg": (
        "[virtual_pins]\n\n[save_variables]\n"
        "filename: /usr/data/printer_data/config/variables.cfg\n\n"
        "[gcode_macro START_PRINT]\ngcode:\n  G28\n\n"
        "[gcode_macro _START_PRINT_BED_MESH]\ngcode:\n"
        "  BED_MESH_CALIBRATE ADAPTIVE=1\n"),
    # the user's own hook: the installer must not replace it
    "usr/data/printer_data/config/tuning.cfg": (
        "[load_cell_probe]\nsensor_type: hx711\n\n"
        "[bed_mesh]\nmesh_min: 5,5\nmesh_max: 300,300\n"
        "zero_reference_position: 153, 173.3\n\n"
        "[gcode_macro _SAF_ON_CANCEL]\ngcode:\n  M117 cancelled\n"),
    "usr/data/printer_data/config/moonraker.conf": (
        "[server]\nhost: 0.0.0.0\n\n[update_manager]\n"),
    "usr/data/printer_data/config/variables.cfg": "[Variables]\n",
    "usr/data/pellcorp/k1/readme.md": "simple af\n",
    "usr/data/klipper/klippy/klippy.py": "",
    "usr/data/klipper/klippy/plugins/__init__.py": "",
    "usr/data/klipper/klippy/extras/virtual_pins.py": "",
    "usr/data/klipper/.git/info/exclude": "# git ls-files --others\n",
    "dev/serial/by-id/creality-laser": "",
    "etc/init.d/S55klipper_service": "#!/bin/sh\n",
    "etc/init.d/S56moonraker_service": "#!/bin/sh\n",
}

PI_PRINTER_CFG = """\
[include mainsail.cfg]

[printer]
kinematics: cartesian

[stepper_x]
position_max: 235

[stepper_y]
position_min: -5
position_max: 235

[bltouch]
sensor_pin: ^PB1
x_offset: -44
y_offset: -6

[safe_z_home]
home_xy_position: 117.5, 117.5

[bed_mesh]
mesh_min: 10, 10
mesh_max: 190, 225

[virtual_sdcard]
path: ~/printer_data/gcodes
"""

PI_FILES = {
    "home/pi/printer_data/config/printer.cfg": PI_PRINTER_CFG,
    "home/pi/printer_data/config/mainsail.cfg": (
        "[gcode_macro CANCEL_PRINT]\ngcode:\n"),
    "home/pi/printer_data/config/moonraker.conf": "[server]\nhost: 0.0.0.0\n",
    "home/pi/printer_data/moonraker.asvc": (
        "klipper_mcu\nwebcamd\nMoonCord\nKlipperScreen\nmoonraker-telegram-bot"
        "\nmoonraker-obico\nsonar\ncrowsnest\nnotify\n"),
    "home/pi/klipper/klippy/klippy.py": "",
    "home/pi/klipper/klippy/extras/__init__.py": "",
    "home/pi/klipper/.git/info/exclude": "",
    "etc/systemd/system/klipper.service": (
        "[Service]\nExecStart=/home/pi/klippy-env/bin/python "
        "/home/pi/klipper/klippy/klippy.py\n"),
    "etc/udev/rules.d/.keep": "",
}

PI_USB = ("5A1F012345",)


def build(root, files, usb=()):
    for name, text in files.items():
        p = os.path.join(root, name)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w") as f:
            f.write(text)
    for i, sn in enumerate(usb):
        d = os.path.join(root, "sys/bus/usb/devices/1-%d" % (i + 1,))
        os.makedirs(d)
        for k, v in (("idVendor", "1a86"), ("idProduct", "55d3"),
                     ("serial", sn)):
            with open(os.path.join(d, k), "w") as f:
                f.write(v + "\n")
    return root


def k1(root, extra=None):
    files = dict(K1_FILES)
    files.update(extra or {})
    return build(root, files)


def pi(root, extra=None, usb=PI_USB):
    files = dict(PI_FILES)
    files.update(extra or {})
    return build(root, files, usb)


def snapshot(root):
    """{relative path: content or "-> link"} of everything under root, and
    {relative path + "/": "dir"} for each folder (an empty one counts)."""
    out = {}
    for d, dirs, files in os.walk(root):
        for n in dirs + files:
            p = os.path.join(d, n)
            rel = os.path.relpath(p, root)
            if os.path.islink(p):
                out[rel] = "-> " + os.readlink(p)
            elif os.path.isdir(p):
                out[rel + "/"] = "dir"
            elif os.path.isfile(p):
                with open(p, "rb") as f:
                    out[rel] = f.read()
    return out
