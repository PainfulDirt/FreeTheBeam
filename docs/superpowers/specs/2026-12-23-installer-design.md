# Universal installer (FreeTheBeam 1.0.0): design

Status: written 2026-12-23 for the 1.0.0 branch (`next-1.0.0`). The owner
asked for it and is not available for questions. Their review of the
branch, before they release 1.0.0, is the approval of this spec.

## Goal

One command sets up everything FreeTheBeam needs on a printer:

- the plugin,
- the driver and its start at boot,
- the helper service (on the same host, on a helper computer, or on the
  printer itself),
- the `[lidar]` section, written from questions about the printer and
  where the LiDAR sits on the toolhead,
- the macros, the print hooks, the slicer snippets and Moonraker's update
  entry,
- a check that it all answers.

It must also update an install, uninstall it, and repair a broken one.

"Done" means all of the following:

- A K1 Max with Simple AF gets a working setup from `sh install.sh` with
  only Enter pressed.
- A Klipper host (Pi/PC, mainline Klipper or Kalico, systemd) with the
  module on its USB gets the same, after the mount questions.
- `sh install.sh helper PRINTER_IP` sets up a K1's helper computer.
- Running the installer again changes nothing that the user edited.
  `upgrade` re-applies the saved answers without asking.
- `uninstall` takes back everything that the installer did, from a
  record of it, and nothing else.
- `--dry-run` shows every action without doing any of them.
- Everything is tested in a fake root, so nothing is written to the
  test machine.

## Who runs what

| Target | Detected by | Klipper | Driver start | Helper |
|---|---|---|---|---|
| `k1` | `/usr/data/pellcorp` (Simple AF), `/usr/data/klipper` | Kalico, `klippy/plugins` | `/etc/init.d/S57freethebeam` runs `k1max/lidar-start.sh` | none / on the printer (`service_local`) / helper computer (bridge + `helper-ip`) |
| `host` | systemd + a Klipper checkout + `printer_data` | mainline (`klippy/extras`) or Kalico (`klippy/plugins`) | systemd `lidar-direct` (+ udev rule pinned to the module's serial) | same host (`lidar-helper`, default) / none / another computer |
| `helper` | asked for (`install.sh helper IP`) | (none) | (none) | `k1-lidar` via `helper/install.sh` |

Refused, with the reason:

- stock Creality firmware on a K1 (no Kalico plugin loader);
- delta or polar kinematics;
- no Klipper found;
- Python older than 3.8 (the K1 has 3.8.2).

## Layout

```
install.sh                 POSIX sh: finds python3 >= 3.8, runs installer/ftb_install.py
get.sh                     bootstrap: git clone to the right place, then install.sh
installer/
  ftb_install.py           CLI: install (default), upgrade, uninstall, check, helper
  ftb/detect.py            Env: paths, flavour, config, module, existing install
  ftb/klipcfg.py           Klipper config reader (includes, globs, SAVE_CONFIG) and the include editor
  ftb/presets.py           printer presets (k1max, ender3v3se, generic) and mount geometry
  ftb/ask.py               questions: interactive, --yes defaults, --answers file
  ftb/generate.py          the files under <config>/freethebeam/
  ftb/actions.py           Plan of actions (link, write, edit, unit, run): dry-run, apply, record, undo
  ftb/targets.py           the plan for k1 / host / helper
  ftb/moonraker.py         idle check, restart, run LIDAR_STATUS / LIDAR_SETUP_CHECK, read the answers
  tests/                   unittest, fake roots
```

Only the standard library is used, and all code runs on Python 3.8.
`--root DIR` puts every path under DIR (the tests use it).
`--systemctl`, `--udevadm` and `--moonraker URL` replace the tools, so the
tests can fake them.

## Questions

Every question has a detected default and a one-line explanation.
`--yes` takes all the defaults. `--answers FILE` (JSON) gives answers by
key. The answers are saved in `freethebeam/install.json`, which `upgrade`
reads.

1. **target**: detected; confirm.
2. **printer**: preset `k1max`, `ender3v3se` or `generic`.
   - A preset sets the mount, the mesh limits, the calibration lines and
     the touch method.
   - The bed size always comes from `[stepper_x]`/`[stepper_y]`.
3. **mount**, asked unless the preset is the stock K1 Max mount:
   - `x_offset`, `y_offset`: from the nozzle to the middle of the laser
     line, in mm. + is towards +X (right) and +Y (back). Ruler values are
     enough; `LIDAR_OFFSET_CALIBRATION` measures them later.
   - orientation: the line must run along X.
     - The same way round as the K1 Max gives `x_dir: -1`.
     - Turned by 180° gives `x_dir: 1`.
     - A wrong choice shows up as a mirrored offset calibration.
   - height of the module's window above the nozzle tip, `h` in mm.
     - The module reads 25-28 mm below itself, so
       `scan_z = round(26.5 - h, 1)` and `offset_z = scan_z`.
     - Refused when `h <= 0`: the module would hang below the nozzle.
     - Warned when `scan_z` is under 2 or over 10.
   - The installer then shows the area the LiDAR can reach (the same
     formula as `Lidar._laser_area`) and the share of the bed that it
     covers. It warns under 60 %.
   - `camera` stays on only with `x_dir: -1`: the photo analysis assumes
     the K1 Max mount.
4. **touch**:
   - detected in this order: `load_cell` if there is `[load_cell_probe]`;
     `probe` if there is a `[probe]`/`[bltouch]`/eddy/beacon/cartographer
     section; else `none`;
   - `gcode` asks for `touch_gcode` and `touch_result`.
5. **mesh limits**:
   - default `[bed_mesh] mesh_min/mesh_max`, else the travel 5 mm in;
   - the K1 Max preset keeps its own (Y ends at 265).
6. **zero reference**: when `[bed_mesh]` has no `zero_reference_position`,
   the installer offers one:
   - default: `[safe_z_home] home_xy_position`, else the middle of the bed;
   - it is written as a `[bed_mesh]` override in the generated file, and
     only when `[bed_mesh]` exists.
7. **helper**:
   - k1: `local` (default without a helper IP) or `remote IP`, both
     shown with their trade-offs;
   - host: same host (default), none, or another computer;
   - numpy/PIL are checked, and the camera calibrations need them.
8. **hooks**:
   - On Simple AF, the `_SAF_*` hook macros that the user hasn't defined
     are generated. Their line goes into the user's own hooks when they
     already exist.
   - Elsewhere only instructions are written, because START_PRINT macros
     differ too much to edit safely.
9. **moonraker**:
   - The update manager entry: yes.
   - The LiDAR camera as a webcam: yes for the K1 Max mount.
10. **restart**: restart Klipper now, only when it is idle.

## Generated files

Everything goes into `<config>/freethebeam/`, and `printer.cfg` gets one
line, `[include freethebeam/freethebeam.cfg]`. The line goes before the
`SAVE_CONFIG` block, and the file is backed up first.

| File | Contents | On upgrade |
|---|---|---|
| `freethebeam.cfg` | includes the others in order, `user.cfg` last | rewritten |
| `lidar.cfg` | `[lidar]` from the answers; on k1, the driver shell command and `LIDAR_DRIVER`; `[save_variables]`, `[exclude_object]` and `[virtual_pins]` only if missing; the `[bed_mesh]` zero-reference override if chosen | rewritten if unchanged since the last write, else `.new` |
| `macros.cfg` | `klipper/lidar.example.cfg`, without the virtual-pin switches when there are no virtual pins, and without the macros the user already defines elsewhere (listed) | same |
| `hooks.cfg` | Simple AF `_SAF_*` hooks (only free ones) and `_START_PRINT_BED_MESH` → `_LIDAR_START_PRINT_MESH` with SAF's own after-mesh hook kept | same |
| `user.cfg` | empty with comments: your overrides (a later `[lidar]` overrides single options) | never touched |
| `moonraker.conf` | `[update_manager freethebeam]` (git_repo, `managed_services`); included from moonraker.conf. The LiDAR webcam goes in through Moonraker's API instead (a config-defined webcam is read-only; the driver's `--webcam` switch toggles a database entry), and `uninstall` removes it | rewritten if unchanged |
| `next-steps.txt` | hook lines still to add, the slicer's START_PRINT line and layer-change G-code, the first calibrations | rewritten |
| `install.json` | version, answers, sha256 of each generated file, record of every action | rewritten |
| `backup/<stamp>/` | each file the installer changed, as it was | kept |

## Plugin and services

- Links: `lidar.py`, `lidar_checks.py` and `filament_store.py` go into
  `klippy/plugins` (Kalico) or `klippy/extras`.
  - The names are added to Klipper's `.git/info/exclude`, so Moonraker
    doesn't report Klipper as dirty.
  - A file or link that is there already and not ours (another checkout)
    stops the install unless `--replace` is given. It is then backed up.
- host:
  - the units `lidar-direct` and `lidar-helper` run the code from this
    checkout, so an update by git or Moonraker needs only a restart;
  - the udev rule is pinned to the module's USB serial, as in
    `host/install.sh`;
  - the services are added to `moonraker.asvc` so Moonraker may restart
    them;
  - `host/install.sh` stays for manual installs.
- k1: `/etc/init.d/S57freethebeam` starts `k1max/lidar-start.sh` in the
  background (`restart` → `lidar-start.sh restart`); `helper-ip` is
  written for a remote helper.
- Klipper restart:
  - k1: `/etc/init.d/S55klipper_service restart`;
  - host: `systemctl restart <klipper unit>`;
  - only when Moonraker says `print_stats.state` is not printing or
    paused; otherwise the installer says to restart later.
- Check:
  1. after the restart, wait for `klippy_state == ready`;
  2. run `LIDAR_STATUS` and `LIDAR_SETUP_CHECK` through Moonraker;
  3. print their output (from `/server/gcode_store`).

  Neither command moves the printer. The installer never talks to the
  module itself.

## Upgrade, uninstall, check

- `upgrade` (also Moonraker's update, followed by `install.sh upgrade`):
  1. load `install.json`;
  2. detect again;
  3. regenerate the files with the rules above;
  4. re-link;
  5. rewrite the units and the init script;
  6. restart the driver/helper;
  7. restart Klipper if idle.
- `uninstall`:
  - undoes the recorded actions in reverse: links (only ours), units,
    udev rule, init script, include lines (only the exact line added),
    exclude lines, asvc lines;
  - moves `freethebeam/` to `freethebeam.removed-<stamp>`;
  - the saved variables stay in `variables.cfg`.
- `check`: what is installed, whether the links point here, whether the
  driver/helper processes or units run, whether the socket exists, and
  the setup check through Moonraker if Klipper is up.

## Errors and safety

- Every write first backs up the file it changes.
- A failed action stops the run and prints what was done. The record is
  written after every action, so `uninstall` still works after a failed
  install.
- No restart while printing, and nothing that moves the printer.
- The module is never sent anything by the installer. The only module
  traffic is the setup check's own read-only requests.
- Two printer_data folders (multi-instance): asks which one (`--instance`).

## Testing

- Fake roots for a K1 (Simple AF tree, Kalico, includes, `SAVE_CONFIG`
  block, existing `_SAF_` hooks) and for a Pi (mainline, `klippy/extras`,
  `~/printer_data`, `safe_z_home`, bltouch). Fake USB devices like
  `host/tests`, fake `systemctl`, `udevadm` and Moonraker (a small
  `http.server` in a thread).
- Per answer set, what is checked:
  - the generated files parse with Klipper's rules;
  - the generated `[lidar]` loads into `lidar.Lidar` with the klipper test
    fixture;
  - the hook macros render with jinja2;
  - install, upgrade (with and without user edits) and uninstall leave the
    tree as expected (uninstall: the same as before, except the backups
    and the `.removed` folder).
- On the real K1: `--dry-run` only, because the development printer has
  its own setup. On the Pi: `helper --dry-run`.

## Not in 1.0.0

- Editing a non-Simple-AF START_PRINT macro: the lines are only printed.
- Mounting hardware (STLs).
- Printers without Klipper.
