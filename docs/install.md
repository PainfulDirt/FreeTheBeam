# Install with `install.sh`

One command sets up the plugin, the driver and its start at boot, the helper
service, the `[lidar]` section, the macros and Moonraker's update entry. It
asks a few questions, and every question it can has a default.

The installer works on:

- a **K1 Max with Simple AF** (Pellcorp) and Kalico,
- a **Klipper host**: a Raspberry Pi or PC with systemd, running Klipper or
  Kalico, with the LiDAR module on its USB,
- a **helper computer** for a K1.

It refuses Creality's stock firmware, delta and polar printers, and Python
older than 3.8. To install by hand instead, see the guides for the
[K1 Max](install-k1max.md), [other printers](install-other-printer.md) and
the [helper](install-helper.md).

## 1. Run it

### K1 with Simple AF

On the printer, as root:

```
git clone https://github.com/PainfulDirt/FreeTheBeam.git /usr/data/FreeTheBeam
sh /usr/data/FreeTheBeam/install.sh
```

On a K1 Max with the LiDAR where Creality mounted it, you can press Enter at
every question.

### Klipper host (Pi or PC)

On the computer that runs Klipper, with the module plugged in:

```
git clone https://github.com/PainfulDirt/FreeTheBeam.git ~/FreeTheBeam
sudo sh ~/FreeTheBeam/install.sh
```

Have a ruler ready: the installer asks where the module sits (see
[Measuring the mount](#measuring-the-mount)).

### Helper computer for a K1

A second computer (a Pi 4 is plenty) can do the analysis for a K1. On that
computer, from a checkout of this repo:

```
sudo sh install.sh helper K1_IP
```

It installs the `k1-lidar` service and lets only `K1_IP` connect. It asks no
questions. On the K1, run `install.sh` too, answer `remote` to "Where the
analysis runs" and give the helper's IP address. Both ends let in only the
other's address, so give IP addresses (IPv4), not host names.

### Without cloning first

```
curl -fsSL https://raw.githubusercontent.com/PainfulDirt/FreeTheBeam/main/get.sh | sh
```

`get.sh` clones the repo to the right place for the machine
(`/usr/data/FreeTheBeam` on a K1, `~/FreeTheBeam` elsewhere), or updates
the checkout that is there (`git pull --ff-only`), and runs `install.sh`.
The questions are read from the terminal, so they work through the pipe.

- On a K1, run it as root (you are root there).
- On a Pi or PC, run it as your normal user, the one Klipper runs as, and
  without `sudo`: the checkout goes into your home folder and stays yours,
  and `get.sh` runs `install.sh` through `sudo` itself. Run as root, it
  stops and says so.
- Options for `install.sh` go after `sh -s --`, e.g.
  `... | sh -s -- --dry-run`. `FTB_DIR=DIR` clones somewhere else.

Keep the checkout. The plugin and the services run from it.

## 2. What it asks

Press Enter to take the value in brackets. The **key** is the name to use in
an [answers file](#3-without-questions). Some questions only appear on some
machines.

| Key | Question | Default | Notes |
|---|---|---|---|
| `target` | Install for | what was detected (`k1` or `host`) | Only the detected value is accepted. |
| `printer` | Printer preset | K1: `k1max`. Host: `generic` | `k1max` (K1 only): stock mount, mesh limits, load cells. `generic`: any Cartesian or CoreXY printer, asks for the mount. `ender3v3se` (host only): asks for the mount, 215 x 215 mesh, `NOZZLE_TOUCH`. |
| `x_offset` | X offset of the LiDAR, mm | -36 | Not asked with `k1max`. + is right of the nozzle. |
| `y_offset` | Y offset, mm | -21.2 | Not asked with `k1max`. + is behind the nozzle. |
| `orientation` | `same` or `turned` | `same` | Not asked with `k1max`. |
| `mount_height` | Height of the module's window above the nozzle tip, mm | 23.5 | Not asked with `k1max`. Sets the scan height. |
| `touch` | Nozzle touch for the calibrations | the preset's, else found in your config | `load_cell`, `probe`, `gcode` or `none`. See [the touch methods](install-other-printer.md#4-touch-method). |
| `touch_gcode` | Touch command | `NOZZLE_TOUCH` | Only with `touch` = `gcode`. |
| `touch_result` | Status value with the contact Z | `nozzle_touch:last_touch_z` | Only with `gcode`. Written as `object:key`. |
| `mesh_min` | Mesh area from X,Y | the preset's, else `[bed_mesh]`, else 5 mm inside the travel | Keep clear of clips and wipers. |
| `mesh_max` | Mesh area to X,Y | as above (`k1max`: 270,265) | |
| `zero_ref` | `[bed_mesh] zero_reference_position` | `[safe_z_home]`, else the middle of the bed | Only asked if `[bed_mesh]` exists and has none. Must be where Z is homed or touched. `none` leaves it out. |
| `helper` | Where the analysis runs | K1: `local`. Host: `same_host` | K1: `local`, `remote`, `none`. Host: `same_host`, `none`. See below. |
| `helper_ip` | Helper computer's IP address | (none) | Only with `remote`. The IP address (IPv4, e.g. `192.168.1.40`): the K1 lets in only that address, so a host name would never connect. |
| `driver_serial` | The module's USB serial | the one module found | Host only. The one module found wins over a saved serial (a swapped module). A serial given or saved that none of the modules plugged in has is asked for again, the modules found as the choices; with `--yes` and `upgrade` the installer refuses. |
| `hooks` | Hook into Simple AF's print macros | yes | K1 only. Adds only hooks you haven't defined. |
| `update_manager` | Add to Moonraker's update manager | yes if there is a `moonraker.conf` | |
| `webcam` | Add the module's IR camera as a webcam | yes with `k1max` and Moonraker | Shows while the `LiDAR_Camera` switch is on. |
| `restart` | Restart Klipper when done | yes | Only when it is idle. |

### Where the analysis runs

| Answer | What you get |
|---|---|
| `local` (K1) | Runs on the K1. Slower. No camera or flow calibrations (no numpy there). |
| `remote` (K1) | Everything. Also run `sh install.sh helper K1_IP` on the other computer. |
| `same_host` (host) | Everything. The camera and flow calibrations need numpy and PIL: `apt install python3-numpy python3-pil`. |
| `none` | Basic scans only: no meshes, no first-layer check. |

### Measuring the mount

A ruler is enough. `LIDAR_OFFSET_CALIBRATION` measures the offsets exactly
later. Stand in front of the printer.

- **`x_offset`**: how far left or right the middle of the laser line (the
  module's window) is from the nozzle. Right is +, left is -.
- **`y_offset`**: how far behind or in front of the nozzle it is. Behind
  (towards the back of the printer) is +, in front is -.
  A module 36 mm left of and 21.2 mm in front of the nozzle is `-36`,
  `-21.2`.
- **`orientation`**: the laser line must run along X (left to right).
  `same` means the module sits the same way round as on a K1 Max, `turned`
  means rotated by 180°. Not sure? Take `same`. A wrong choice shows up as a
  mirrored result in `LIDAR_OFFSET_CALIBRATION`; run the installer again and
  change it.
- **`mount_height`**: with the nozzle just touching the plate, measure from
  the plate up to the bottom of the module's window.

The module reads about 26.5 mm below its window, so the nozzle height for
scans is 26.5 minus `mount_height` (23.5 mm gives 3 mm).

A `mount_height` of 0 or less is refused (the module would hang below the
nozzle), and so is more than 25.5 (the plate is out of its range). The
installer warns above 24.5 (scans less than 2 mm above the plate) and below
16.5 (more than 10 mm above it).

The installer then prints the area the LiDAR can reach and how much of the
mesh area that covers. Under 60 % it warns: meshes and the first-layer check
skip the rest. Mount the module closer to the nozzle to reach more.

The camera calibrations expect the module the same way round as on a K1 Max
(`same`).

## 3. Without questions

| Flag | Effect |
|---|---|
| `--yes` | take every default |
| `--answers FILE` | take answers from a JSON file, keys as in the table above |
| `--dry-run` | show every action and do none of them |
| `--preset NAME` | choose the printer preset (`k1max`, `generic`, `ender3v3se`) |
| `--replace` | replace plugin files or links that are not from this checkout (they are backed up), and go on past a `[lidar]` section of your own |
| `--no-restart` | don't restart Klipper |
| `--instance NAME` | which `printer_NAME_data` to use |
| `--home DIR` | the home folder that holds `klipper`, if it is another user's |
| `--moonraker URL` | Moonraker's address (default `http://127.0.0.1:7125`) |
| `--repo DIR` | the checkout to install (default: the one `install.sh` is in) |
| `--root DIR` | work in a copy of a file system under `DIR` (for testing) |

`sh install.sh` passes every argument on to `installer/ftb_install.py`;
`sh install.sh --help` lists them.

An answers file for a Pi. Keys you leave out are still asked, or take their
default with `--yes`:

```json
{
  "printer": "generic",
  "x_offset": 30,
  "y_offset": 0,
  "orientation": "same",
  "mount_height": 23.5,
  "touch": "probe",
  "mesh_min": [10, 10],
  "mesh_max": [220, 220],
  "helper": "same_host"
}
```

```
sudo sh ~/FreeTheBeam/install.sh --yes --answers pi.json --dry-run
```

Check the output, then run it again without `--dry-run`.

`--yes` stops with an error when a question has no default, such as
`driver_serial` when no module (or more than one) is found, or when the
serial given or saved is none of the modules plugged in.

The exit code is 0 when it worked, 1 when the installer refused (it prints
why) and 2 on an error. An error the installer has no words for (a bug)
prints one line and puts the details in `freethebeam/install-error.log`.

## 4. What it writes

`<config>` is Klipper's config folder (`printer_data/config`). The
installer's own files are in `<config>/freethebeam/`:

| File | Contents | On upgrade |
|---|---|---|
| `freethebeam.cfg` | includes the others, `user.cfg` last | rewritten |
| `lidar.cfg` | `[lidar]` from your answers, and sections your config is missing | rewritten if you didn't edit it, else `.new` |
| `macros.cfg` | the LiDAR macros and switches, without macros you already define | same |
| `hooks.cfg` | Simple AF print hooks (K1) | same |
| `user.cfg` | **your overrides** | never touched |
| `moonraker.conf` | `[update_manager freethebeam]` | rewritten if you didn't edit it |
| `next-steps.txt` | what is left for you to do | rewritten |
| `helper-ip` | K1 with a remote helper: its IP (`k1max/lidar-start.sh` reads it) | rewritten |
| `install.json` | version, your answers, a record of every action | rewritten |
| `install-record.json` | during a run: the record so far. Left behind only by a run that stopped, which `uninstall` still takes back | removed |
| `install-error.log` | only after an unexpected error: the details, for a bug report | kept |
| `backup/<stamp>/` | every file the installer changed, as it was | kept |

Outside that folder:

| What | Where |
|---|---|
| one line, `[include freethebeam/freethebeam.cfg]` | `printer.cfg`, before the `SAVE_CONFIG` block |
| links to `lidar.py`, `lidar_checks.py`, `filament_store.py` | `klippy/plugins` (Kalico) or `klippy/extras` |
| the same three names | Klipper's `.git/info/exclude`, so Moonraker doesn't call Klipper dirty |
| an include line | `moonraker.conf` |
| a webcam entry | Moonraker's database |
| K1: init script | `/etc/init.d/S57freethebeam` |
| host: services | `lidar-direct`, `lidar-helper` (systemd), and `freethebeam`: a one-shot that restarts them, run by Moonraker's update manager after an update |
| host: udev rule, for your module's serial only | `/etc/udev/rules.d/60-creality-lidar.rules` |
| host: the service names | `printer_data/moonraker.asvc`, so Moonraker may restart them |

Moonraker reads its config only when it starts, so when its include or
`freethebeam/moonraker.conf` changed the installer restarts Moonraker too
(only when the printer is idle, like Klipper).

To change a setting, put it in `user.cfg`. It is read last, so a `[lidar]`
section there overrides single options:

```
[lidar]
mesh_max: 260, 260
```

The installer never:

- restarts Klipper, the driver or the helper while a print is running or
  paused (nor, on a host, re-runs the udev rules of the serial devices:
  `udevadm trigger`),
- moves the printer,
- sends anything to the LiDAR module itself (the check after install runs
  `LIDAR_STATUS` and `LIDAR_SETUP_CHECK` through Moonraker),
- edits your macros. On a printer without Simple AF it only tells you which
  lines to add to your `START_PRINT`.

## 5. After the install

If Klipper is idle it is restarted, and the installer prints the output of
`LIDAR_STATUS` and `LIDAR_SETUP_CHECK`. Then read
`freethebeam/next-steps.txt` (it opens in Fluidd's or Mainsail's config
editor).

### Slicer

Turn object labels on (`exclude_object`). Add to your `START_PRINT` line
(OrcaSlicer):

```
FIRST_LAYER_HEIGHT=[initial_layer_print_height] FILAMENT_TYPE={filament_type[initial_extruder]} FILAMENT_NAME="{filament_settings_id[initial_extruder]}" NOZZLE=[nozzle_diameter] PRINT_MIN={first_layer_print_min[0]},{first_layer_print_min[1]} PRINT_MAX={first_layer_print_max[0]},{first_layer_print_max[1]}
```

Add to the layer-change G-code, each on its own line (the second is
optional, for the mid-print top check):

```
{if layer_num == 1}_FIRST_LAYER_AFTER{endif}
_LIDAR_LAYER_CHECK LAYER={layer_num + 1}
```

### Print hooks

On Simple AF, `hooks.cfg` covers the hooks you hadn't defined. For the ones
you had, `next-steps.txt` shows the line to add to your macro. On other
printers, add the lines to your own print macros; the
[hook table](install-k1max.md#4-config) says where each one goes.

With `Purge_Check` off, the purge hook runs the purge Simple AF would run
without it: your `LINE_PURGE` if you have one, else its `_LINE_PURGE`
(`_LIDAR_PURGE`'s `variable_line_purge` in `hooks.cfg`). A `_LIDAR_PURGE`
of your own whose `variable_line_purge` names a purge keeps it.

### First calibrations

Home first and keep the plate clear. With `helper` = `none`, the steps that
need the helper service (timing, meshes) don't work.

1. `LIDAR_STATUS`: the driver answers.
2. `G28`, then `LIDAR_TIMING`: the frame timing.
3. `LIDAR_OFFSET_CALIBRATION`: prints a small cross and saves where the laser
   looks. The defaults are 250 °C nozzle and 70 °C bed; set
   `EXTRUDER_TEMP=` and `BED_TEMP=` for your filament. The cross is at about
   X135-165 Y133-167.
4. `LIDAR_SETUP_CHECK`: what works and what is missing.
5. With a helper (`local` counts) and a touch method: `LIDAR_PLATE NAME=textured_pei`
   (name your plate), then `LIDAR_MESH_CALIBRATION` (clear plate, bed at
   print temperature).
6. `LIDAR_MESH`, then `MESH_COMPARE A=lidar B=<your probe mesh profile>`.
7. Switch on what you trust: `LiDAR_Mesh`, `First_Layer_Check` and the rest.
   Without virtual pins (mainline Klipper) use the saved variables, e.g.
   `SAVE_VARIABLE VARIABLE=sw_lidar_mesh VALUE=1`.

## 6. Upgrade, uninstall, check

Run these with the same checkout. On a host, add `sudo`.

```
sh install.sh check
sh install.sh upgrade
sh install.sh uninstall
```

**Upgrade** applies your saved answers to the new version without asking. It
rewrites the generated files, links and services, restarts the driver and
helper (not while a print runs or is paused), and restarts Klipper if idle. Update the checkout first (`git pull`,
or Moonraker's update manager), then run `upgrade`. **Also run it after a
Moonraker update**: the update changes the code but not the generated files.

A helper computer keeps its own copy of the code. After an update, run
`git pull` there and `sudo sh install.sh helper K1_IP` again. The helper and
the printer must run the same version.

To **change an answer**, run `sh install.sh` again. Your saved answers
(from `install.json`) are then the defaults, so Enter keeps them, and so
does `--yes`. `upgrade` takes no `--answers` or `--preset`. The saved
answers include the preset's mount (`k1max`: offsets, orientation, scan
height, calibration lines), which isn't asked: a later correction of the
preset reaches your install only through a fresh one (`uninstall`, then
`sh install.sh`) or an answers file.

**Check** shows what is installed, whether the links point at this checkout,
whether the driver and helper run, whether the socket exists, and the setup
check if Klipper is up. A Klipper that answers `Unknown command` to
`LIDAR_SETUP_CHECK` runs no plugin of this checkout's: run `sh install.sh`.

**Uninstall** takes back what the installer recorded: its links, services,
init script, udev rule, include lines and the webcam entry it added. It
refuses while a print runs or is paused, `--yes` and `--dry-run` too: the
driver stops with it, and a LiDAR command in the print would then fail and
stop the print. Run it after the print. A file
you changed since the installer wrote it stays, and uninstall lists it.
Then it restarts Klipper if it is idle (not with `--no-restart`, nor if you
answered no to `restart`). On a K1 the driver keeps running until the next
boot. Services that `host/install.sh` had installed and enabled before get
their unit files back, stay enabled and are started again. `/var/lib/lidar-helper` (host) is removed if it is empty and kept if
the helper saved data in it. `freethebeam/helper-ip` goes with the rest.
These stay:

- your calibration values in `variables.cfg`,
- the folder `freethebeam.removed-<stamp>` (your `user.cfg` and the backups
  are in it),
- the checkout.

Remove by hand the hook lines you added to your own macros and the lines you
added in the slicer. Without FreeTheBeam those commands don't exist.

There is no uninstall for a helper computer set up with `install.sh
helper`. Remove it by hand: `sudo systemctl disable --now k1-lidar`, then
delete `/etc/systemd/system/k1-lidar.service` and `/opt/k1-lidar`
(`/var/lib/k1-lidar` holds its reports).

## 7. Troubleshooting

**Refused: `lidar.py` is already there and not ours.** It is a file, or a
link into another checkout. Run the installer from that checkout, or add
`--replace` to take over (the old one is backed up).

**Several `printer_data` folders.** Say which one:
`sh install.sh --instance 1` uses `printer_1_data` and the `klipper-1`
service. `--instance default` uses the plain `printer_data` and the
`klipper` service.

**No module found, or several CH343 devices.** The module is a CH343 USB
serial device (`1a86:55d3`), and some printer boards use the same chip.
Unplug and replug the module to see which one it is, then:

```
udevadm info -a /dev/ttyACM0 | grep serial
```

Give that serial at the `driver_serial` question, or as
`"driver_serial": "..."` in an answers file. A saved or given serial that
none of the modules plugged in has (another module, or a typo) is not used:
`sh install.sh` asks you to choose among the ones found, and `--yes` or
`upgrade` refuse and name them.

**Klipper is printing.** Nothing is restarted: not Klipper, and not the
driver or the helper either. Restart them when the print is done (a
`RESTART` in the console is not enough, the plugin only reloads with the
service):

```
sh /etc/init.d/S57freethebeam restart          # K1: the driver
/etc/init.d/S55klipper_service restart         # K1: Klipper
sudo systemctl restart lidar-direct klipper   # host (and lidar-helper)
```

On a host the new udev rule is read but not applied to the module yet:
replug its USB cable, or run `sudo udevadm trigger --subsystem-match=tty`
after the print.

**Refused: the checkout's path has a space in it.** The service and boot
lines can't take a space (or one of `% " ' \ $ ;` and a backquote). Move
the checkout, e.g. to `~/FreeTheBeam`, and run the installer from there.

**Stock Creality firmware.** Install
[Simple AF](https://pellcorp.github.io/creality-wiki/) first. The stock
firmware can't load the plugin.

**Delta or polar kinematics.** Not supported: X and Y must move
independently (Cartesian, CoreXY).

**"kept ... .new" after an upgrade.** You edited a generated file, so it was
left alone and the new version is next to it as `.new`. Compare the two.
Either merge the changes into your file, or move your edits to `user.cfg`
and copy the `.new` file over the old one.

**Refused: a `[lidar]` section of your own (you installed by hand
before).** The installer finds a `[lidar]` outside `freethebeam/` and
stops. It doesn't move anything over for you. Remove your old `[lidar]`
section, the includes of `lidar-k1max.cfg` and the example macros, and
your boot-script line for `lidar-start.sh` (with `S57freethebeam` it would
only start the driver twice, which is harmless). Macros left in your
config are skipped by the installer, so old copies would stay in use. Or
keep your section and add `--replace`: its values are then the defaults of
the questions, `freethebeam/lidar.cfg` is included after it, so its options
win one by one, and `next-steps.txt` lists the options set in both. Use
`--dry-run` first.

On a host the manual install is `host/install.sh`: remove your `[lidar]`
section (and your include of `lidar.example.cfg`). The installer then
replaces its `lidar-direct` (and `lidar-helper`) unit and its udev rule,
says so, and backs them up; `uninstall` puts them back and starts them
again. `/opt/freethebeam` stays: remove it once the new install works.

On a K1, a `k1max/helper-ip` in the checkout (from a manual install) would
win over your answer, so the installer backs it up and removes it when it
names another helper; `uninstall` puts it back.
