# Changelog

All notable changes to FreeTheBeam. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/) (0.x: interfaces may still change
between minor versions).

## [Unreleased]

## [1.1.0] - 2027-01-01

The LiDAR's camera now also checks the X/Y belts.

### Added
- **Belt check** (`LIDAR_XY_CHECK`, macro `LIDAR_XY_CHECK_RUN`): how evenly
  each X/Y motor moves the head, from photos of the empty textured plate:
  bad spots of a belt, a pulley out of true, the difference between arriving
  from the two sides. Reports only. Needs the helper with numpy + PIL and
  the camera. [Details](docs/camera.md#checking-the-xy-belts-lidar_xy_check).
  Run on a K1 Max (two runs of one motor agree within 5.5 µm rms);
  on cartesian printers only tested offline so far, see
  [tested.md](docs/tested.md).

## [1.0.0] - 2026-12-23

One command sets FreeTheBeam up: `sh install.sh` asks which printer, where
the LiDAR sits on the toolhead and where the analysis runs, then writes the
config, links the plugin, sets up the driver (and on a Klipper host the
udev rule and the services), and takes it all back with `uninstall`. The
manual install guides stay for those who want to do it by hand.

### Added
- **Installer** (`install.sh`): sets up a K1 with Simple AF, a Klipper host
  or a K1's helper computer from a few questions (plugin, driver, helper,
  `[lidar]`, macros, Moonraker), with `upgrade`, `uninstall`, `check` and
  `--dry-run`. [Details](docs/install.md).
  It saves its answers in `freethebeam/install.json`, the preset's mount
  (offsets, orientation, scan height, calibration lines) included, and
  `upgrade` and a second `install` keep them: a later correction of a
  preset reaches an install only through a fresh one (`sh install.sh
  uninstall`, then `sh install.sh`) or an answers file, not through
  `upgrade`.
  On a Klipper host Moonraker's update manager restarts the driver and the
  helper after an update (through a small `freethebeam` service), and the
  installer restarts Moonraker when its config changed (only when the
  printer is idle).
  Tested on Python 3.8 to 3.12, BusyBox `sh` and dash, with dry runs on a K1
  Max and a Raspberry Pi and a real install on a Klipper host; see
  [tested.md](docs/tested.md).

### Changed
- `_LIDAR_START_PRINT_MESH` passes the caller's other parameters on to the
  probe mesh when the LiDAR doesn't mesh (`BED_MESH_CALIBRATE ADAPTIVE=...`
  and the rest, e.g. Simple AF's `START_PRINT=1`); before, only `ADAPTIVE`
  went on.
- `k1max/lidar-start.sh` also reads the config folder's `freethebeam/*.cfg`
  (where the installer writes `lidar.cfg`) for `service_local: True`, and
  takes the helper computer's address from `freethebeam/helper-ip` when
  there is no `$LIDAR_HELPER` and no `k1max/helper-ip`.

### Fixed
- Pre-flight, soak and purge check with a skew correction: a move from
  where the toolhead stood took the toolhead's skew-corrected position as
  a G-code one and skewed it again, so near the travel limit (after a mesh
  that ended at the back right) the pre-flight skipped its check at scan
  height ("X306.2 Y286.4 (X307.2 ... with the skew correction), outside
  its travel"), and the soak or the purge patch were refused.

## [0.7.0] - 2026-12-23

Brings FreeTheBeam up to the development K1 Max's state of 2026-12-21: the
fixes of a review of the LiDAR code (service replies, laser, meshes, timing,
helper service, bridge, camera) and new checks around the print. Plus what
another pass over the module firmware and Creality's 1.3.5.19 software
turned up (Ghidra, 2026-12-23): the module's over-temperature reply, its
laser state, the reply's start time for frame timing, a raised-plastic
report taken from Creality's own first-layer check, and how Creality's
first-layer, LiDAR PA and camera PA checks work (docs/protocol.md).

### Added
- **`LIDAR_PREFLIGHT`**: checks the LiDAR before a print (service ping,
  module temperature 5-80 °C, and when homed: the self test and at least
  80% of the laser line seen at scan height over the zero reference). It
  never stops the print: `printer.lidar.preflight_ok` / `preflight_reason`
  hold the result for 3 h, and the hooks in `lidar.example.cfg` skip their
  LiDAR steps when it failed (the mesh uses the probe). It keeps
  START_PRINT's `PLATE=`, filament, first-layer height and `NOZZLE=` as the
  job context of the later checks. New hook `_LIDAR_PREFLIGHT {rawparams}`
  (runs it when a LiDAR switch is on).
- **Learned first-layer map per plate**: the first-layer checks' map of
  thicker and thinner 10 mm cells is kept per plate (START_PRINT's
  `PLATE=`, else `LIDAR_PLATE`) and, with `First_Layer_Learn` on, taken off
  every LiDAR mesh of a print (cells seen in 3 prints, mean removed, at
  most ±0.05 mm a cell). A print whose mesh had the map taken off folds the
  error plus the applied map, so the map converges to the whole error.
- **`LIDAR_SOAK`**: waits until a heated bed stops moving, watching the Z
  home spot and the mesh area's corners with the laser every 40 s until
  they moved less than 0.012 mm against each other twice in a row (a drift
  of all spots alike cancels). For beds that keep moving after they reach
  temperature (the development K1 Max's glass plate). New `LiDAR_Soak`
  switch (off) and hook `_LIDAR_SOAK`; when the LiDAR can't soak,
  `soak_fallback_gcode` in `[lidar]` runs (e.g. your own probe soak), else
  only `printer.lidar.soak_failed` is set.
- **`LIDAR_PURGE_CHECK`**: the start purge as a 20x12 mm patch beside the
  print, scanned before and after; reports its thickness against the
  first-layer height, i.e. how far the Z offset is off (`APPLY=1` corrects
  it by up to ±0.05 mm for this print). New `Purge_Check` switch (off), hook
  `_LIDAR_PURGE` with your line purge as `variable_line_purge` (it runs when
  the switch is off or the patch can't be printed), and the patch macro
  `_LIDAR_PURGE_PATCH`. Service command `purge_analyze`.
- **`LIDAR_LAYER_CHECK`**: mid-print check of the printed tops, report only
  (low over 0.8 mm, high over 0.3 mm against the nozzle's height; at most
  60 s standstill). Hook `_LIDAR_LAYER_CHECK` for the slicer's layer change
  G-code, off until you list layers in its `variable_layers`. Service command
  `layer_analyze`.
- **`LIDAR_PLATE_CHECK`**: looks for something lying on the plate in this
  print's LiDAR scans (mesh, bare-plate scan: no extra scan), a bump over
  0.10 mm across two 1 mm groups or two rows. With the new `Plate_Check`
  switch (off in `lidar.example.cfg`) `_LIDAR_PRINT_SCAN` runs it last with
  `ABORT=1`: debris stops START_PRINT with an error (a pause from inside
  START_PRINT would only take effect after the heating and the purge). It
  also learns the laser exposure each plate needs (`lidar_plate_refl`) and
  says when the plate on the bed needs 4x more or less than the one named.
- `notify_macro` in `[lidar]` (default `_NOTIFY`): your own macro, called as
  `<macro> MSG="..." LEVEL=info|warn|error` for LiDAR warnings, e.g. a
  failed pre-flight; nothing happens when the macro doesn't exist. G-code
  comment characters and backslashes are taken out of the message.
- Status fields `preflight_ok`, `preflight_reason`, `plate_clear`,
  `soak_failed`, `module_temp` (the last module temperature read).
- `LIDAR_SCAN` sets `last_result`: where it scanned, the rows, the
  line-centre height and the module temperature, e.g. for a macro that
  logs the bed's height over time.
- Helper: `trend_log` keeps one JSON line per pre-flight and print check in
  `trend/<kind>.jsonl` in the data folder (a record at most 16 kB, a file
  at most 1 MB: the oldest half goes).
- **`LIDAR_TREND`**: the trend page, `trend.html` in the helper's data
  folder: the saved `lidar_*` / `fl_*` values over time (offsets, zero
  distance, first-layer bias), the pre-flight module temperature and line
  coverage, the latest soak / plate / purge / layer records and the active
  mesh. `LIDAR_PREFLIGHT` updates it too. Made by a helper computer only
  (`helper/lidar_trend.py`, standard library), not by a service on the
  printer.
- `FILAMENT_STORE_EXPORT`: the saved PA, flow and Z offset per filament
  and nozzle as JSON (`export_path` in `[filament_store]`, default
  `filament_store_export.json` next to `printer.cfg`), e.g. for a script
  that writes slicer filament presets.
- **Raised plastic in the first-layer check** (report only): an object with
  at least 8 cells more than max(0.4 mm, 2 x the layer) above the plate
  gets a `raised:` line (cells, highest point): a blob, a curled corner or
  plastic dragged by the nozzle. Taken from Creality's own first-layer
  check in the 1.3.5.19 firmware, which pauses on it; clean 0.2 mm prints
  top out at 0.34-0.40 mm in single cells. Needs the new helper (`fl_analyze`
  adds `raised`, `raised_max` per object and `raised`).
- Driver: `open_flow` answers `over_temp` (and the temperature) when the
  module is at 75 C or more: it streams anyway, the driver no longer treats
  it as a failure. `get_module_info` has the module's own status and the
  laser / fill light state (0x55 with `01`).
- Driver: point-cloud replies carry `t0`, when the reply's first bytes
  arrived (the reply takes ~6 bytes per point to send, so its end depends
  on the point count).
- `LIDAR_TIMING` measures from `t0` when the driver sends it and saves the
  level as `[period, latency, start, end, "t0"]`; dwell and moving scans
  then count from `t0` too, so a frame with more points no longer looks
  older. Values saved before keep counting from the reply's end.
- Module over temperature: when the module is at or over its own 75 °C
  limit, switching the laser on says so in the console (at most every
  10 minutes); `LIDAR_STATUS` warns from 70 °C, and `LIDAR_PREFLIGHT`'s
  upper limit is the module's own 75 °C instead of 80 °C with the new
  driver.
- Module watch: the module's serial number and its own calibration (a
  CRC of `get_module_info`'s `cal`) are saved as `lidar_module`, the first
  time and at each saved `LIDAR_OFFSET_CALIBRATE`. Another module, or the
  same one recalibrated, makes `LIDAR_STATUS` and `LIDAR_PREFLIGHT` (and
  the notify macro) say to run `LIDAR_OFFSET_CALIBRATE`, `LIDAR_TIMING` and
  `LIDAR_GRID_CALIBRATE` again; the pre-flight still passes.
- `LIDAR_STATUS` shows the module's status, laser and fill-light state
  (new driver).

### Changed
- **Saved values are kept per filament and nozzle**: the key is
  `<name>|<nozzle>` (`PLA_Matte|0.4`), the nozzle `FILAMENT_APPLY NOZZLE=`,
  else the saved variable `nozzle_diameter`, else 0.4. Keys saved by 0.6.0
  (no nozzle) count as the 0.4 nozzle's: read when the new key has no
  value, never written. `FILAMENT_STATUS [NOZZLE=]` lists them per nozzle;
  aliases hold for every nozzle.
- Driver: the camera page serves at most resolution 1 (800x600) and gives
  up a capture after 4 s, so a page can't hold the serial port for long
  (the calibration photos keep resolution 3 and 15 s); it sends no
  `Access-Control-Allow-Origin: *` header any more. New option
  `--camera-bind ADDR` (default all addresses).
- `FILAMENT_APPLY` keeps saved values within limits when it applies them
  (flow 0.8-1.2 also for plain numbers, Z offset ±0.15 mm) and says
  "clamped from"; a G-code line that fails is answered with `!!` (and
  passed to an optional start report) while the rest still runs.

### Fixed
- **Service replies are checked** before they are read: a reply without a
  key, or with a value of the wrong type (an older or broken helper), ends
  as a command error ("LiDAR service: bad reply to ...") instead of an
  internal error, which shut Klipper down. `LIDAR_BED_MESH FALLBACK=1`
  falls back to the probe mesh on any error, and a failed first-layer check
  (any error) is skipped with one console line; the print goes on.
- When ending a scan fails (helper gone, timeout), the plugin switches the
  laser off at the driver itself.
- A LiDAR mesh that fails leaves the mesh that was active before the
  command active (it was left with none).
- `LIDAR_TIMING` keeps only each frame's median distance, not the raw
  frames (a long run held megabytes in the Klipper process).
- Nozzle touches (mesh level 5, and `_LIDAR_TOUCH_TEMP` before
  `LIDAR_MESH_CALIBRATION`) wait for a hotter nozzle to cool to `touch_temp`
  + 5 °C first: Kalico's M109 under MPC does not wait while the nozzle
  cools, so the touches could start at print temperature.
- A saved `lidar_timing` that can't be right (period outside 0.05-1 s, or
  a frame window that ends before it starts) is ignored with a log line
  instead of breaking every dwell scan.
- A driver request that timed out is not sent again (the driver may still
  be working on it); the self test and the camera photo are never sent
  twice.
- `LIDAR_SCAN NAME=` takes only `A-Z a-z 0-9 _ . -` without a leading dot
  (the name becomes a file name in the data folder).
- An optional keep-out plugin is asked through `check_segment(p0, p1)`
  when it has one (the older `_blocked(a, b)` still works).
- Helper: the `SKEW_SCAN` strips it keeps until `SKEW_CALIBRATE` are
  bounded (at most 2000 rows in a set and 4 sets, rows as float32: ~2.3 kB
  instead of ~18 kB a row).
- The bridge (`helper/lidar-bridge.py`) survives an error from `accept()`
  or a socket option (it exited, and the helper lost the LiDAR until the
  next `LIDAR_DRIVER`), and `k1max/lidar-start.sh` keeps it running in a
  supervisor loop (started again 5 s after it exits). New option
  `--bind ADDR`.
- Helper: the service refuses to start without `--allow ADDR` or
  `--allow-any` (it accepted any client when no `--allow` was given), and
  `--listen` defaults to `127.0.0.1:7131`. A request line over 4 MB is
  answered with an error and the connection closed (it was read whole into
  memory).
- Helper: `k1-lidar.service` runs as the unprivileged user `k1lidar`
  (it ran as root), may write only `/var/lib/k1-lidar` (0750, group
  `k1lidar`) and is hardened (`NoNewPrivileges`, `ProtectSystem=strict`,
  `ProtectHome`, `PrivateTmp`).
- Helper: the LiDAR flow-band check reads only band files written for its
  own calibration job (`job` in the raw file's header); after a helper
  restart it could analyse another job's files.
- Driver: after stream off the driver knew the laser as still on (the module
  switches it off with the stream); `ambient_points` turned it back on in
  the wrong order.

### Upgrading
- The helper's `firstlayer/corrmap.json` of 0.6.0 (one map) is read as the
  plate `unknown`; it is rewritten per plate at the next check.
- K1 with a helper: run `LIDAR_DRIVER` once after updating, so the bridge
  is started under its supervisor loop.
- To use the pre-flight: add `_LIDAR_PREFLIGHT {rawparams}` to START_PRINT
  after homing and heating the bed, before the mesh, and copy the new
  `_LIDAR_START_PRINT_MESH` and `_LIDAR_PRINT_SCAN` (they skip the LiDAR
  after a failed pre-flight) from `lidar.example.cfg`.
- Pass the nozzle to `FILAMENT_APPLY`: `NOZZLE="{params.NOZZLE|default('')}"`,
  and `NOZZLE=[nozzle_diameter]` to START_PRINT in the slicer (or save
  `nozzle_diameter`). Values saved by 0.6.0 are used for the 0.4 nozzle
  only; with another nozzle they are measured or learned again.
- Run `LIDAR_TIMING` again with the new driver to measure from `t0`.
- New module `klipper/lidar_checks.py`, imported by `lidar.py`: link it
  next to `lidar.py` (install-k1max.md, install-other-printer.md). Run
  `helper/install.sh PRINTER_IP` or `host/install.sh --helper` again: the
  helper needs it too. helper/install.sh also makes the `k1lidar` user and
  hands `/var/lib/k1-lidar` to it. If you start `lidar_service.py` yourself,
  add `--allow <printer address>`.

## [0.6.0] - 2026-12-16

Brings FreeTheBeam up to the development K1 Max's state of 2026-12-14: the
first-layer check judges every object and can act on it, the values the
LiDAR measures are kept per filament, and the after-layer prime keeps off
brim and skirt.

### Added
- **Verdict per object** in the first-layer check: `failed` (no plastic in
  the whole outline), `borderline` (coverage < 80 % or median < 0.7 x the
  layer, after the LiDAR bias: report only), `ok`, or none (measurement not
  clean, or fewer than 100 scanned cells). Holes and thin walls don't fail
  an object: a single wall still puts plastic in every scan row it crosses.
  "Nothing stuck" when no object has any plastic and the bare-plate fit is
  good. Console line `verdicts - ...`, coverage and verdict columns in the
  helper's HTML report.
- **`First_Layer_Action` switch** (off in `lidar.example.cfg`): failed
  objects are excluded (`EXCLUDE_OBJECT`), the print pauses when none would
  be left or nothing stuck; off or at the end of a one-layer print: report
  only. Read from the output pin, else `sw_first_layer_action`.
- **Filament card** `klipper/filament_store.py` (`[filament_store]`): flow,
  learned Z offset, line ramp, LiDAR bias and PA per filament, looked up by
  the exact name, then an alias (`FILAMENT_ALIAS NAME= TO=`), then without a
  trailing ` vN`. `FILAMENT_APPLY` (START_PRINT) sets M221, the Z offset and
  the PA in one step; `FILAMENT_STATUS [NAME=]` shows what is saved and what
  a print would use. `lidar.py` works without it (exact names only).
- `FIRST_LAYER_SCAN ... PRINT_MIN=x,y PRINT_MAX=x,y`: the slicer's whole
  first layer (OrcaSlicer `first_layer_print_min` / `_max`, brim and skirt
  included); the layer-2 prime line keeps off it. `_LIDAR_PRINT_SCAN` passes
  them on when START_PRINT gets them.
- Optional hooks for a start-report plugin (`start_report`, not part of
  FreeTheBeam): mesh source/level, first-layer check state and verdicts.
  Nothing happens without it.

### Changed
- **Pressure advance is saved per filament** (`filament_pa`, from
  `LIDAR_PA_CALIBRATE`, `LIDAR_PA_FLOW_CALIBRATE`, `LIDAR_PA_SAVE`,
  `LIDAR_PA_ANALYZE`) and set by `FILAMENT_APPLY` at print start, instead of
  one `lidar_pa` restored at boot. A cancelled calibration print goes back
  to the PA `FILAMENT_APPLY` set (else the config's).
- First_Layer_Learn leaves failed and excluded objects out: the error is the
  cell-weighted median of the others; nothing learned when none is left.
- `_FIRST_LAYER_OFFSET` and `_LIDAR_FLOW_APPLY` are now wrappers of
  `FILAMENT_APPLY`. `First_Layer_Learn` without an output pin reads
  `sw_first_layer_learn` in Python too (it did only in the macros).

### Fixed
- `FIRST_LAYER_SCAN PHASE=after FINAL=1` (END_PRINT) no longer scans on top
  of a finished multi-layer part when layer 2 never called
  `_FIRST_LAYER_AFTER` (print_stats' layer count, else the toolhead height),
  and no after-scan runs with its height below the nozzle.

### Upgrading
- Link `klipper/filament_store.py` next to `lidar.py`, add `[filament_store]`
  and call `FILAMENT_APPLY NAME="{params.FILAMENT_NAME|default('')}"
  TYPE="{params.FILAMENT_TYPE|default('')}"` in START_PRINT after the nozzle
  touch (replaces `_FIRST_LAYER_OFFSET` + `_LIDAR_FLOW_APPLY`; both still
  work). Take the new `_LIDAR_SWITCHES`, `First_Layer_Action`,
  `_LIDAR_PRINT_SCAN` and `_LIDAR_PRINT_CANCEL` from `lidar.example.cfg`;
  remove the `lidar_pa` lines from your `_LIDAR_SWITCHES_RESTORE`.
- A saved `lidar_pa` is no longer read: save it for your filament, e.g.
  `SAVE_VARIABLE VARIABLE=filament_pa VALUE="{'PLA':0.04}"` (the key is the
  slicer's filament name with spaces as `_`), or recalibrate.
- Update the helper too (verdicts come from its `fl_analyze`; an older
  helper gives no verdicts and nothing is excluded).
- A PA the slicer sends after START_PRINT overrides the saved one: switch
  PA off in the slicer for filaments with a saved PA.

## [0.5.2] - 2026-12-07

Runs on the newer Kalico of Simple AF's `nov2026` branch (Kalico
v2026.10.00-248, the build with `motion_queuing` that plugins such as
klipper-phase-correction need) as well as on the older builds.

### Fixed
- **Kalico `nov2026` API changes**: the toolhead's move history is
  `motion_report.dtrapqs` there (was `trapqs`: `LIDAR_TIMING` and the
  moving mesh scans stopped with an error); the load cell probe has no
  `LOAD_CELL_PROBE` command any more, so nozzle touches (`touch: load_cell`:
  twist and grid calibrations, `MESH_BENCHMARK`, fine meshes with touches)
  use `PROBE PROBE=load_cell_probe` there; `MESH_COMPARE` / `MESH_BENCHMARK`
  read the probe's axis twist compensation as a mesh per probe instead of
  the old `z_compensations` table. Older Kalico builds and mainline Klipper
  behave as before.

### Upgrading
- After updating Kalico, check the frame timing with `LIDAR_TIMING APPLY=0`
  (on the K1 Max it stayed within ~3 ms of the saved values) and run
  `LIDAR_MESH_CALIBRATION` again: `nov2026` reworked the load cell tap
  analysis, and the calibration is measured against nozzle touches.

## [0.5.1] - 2026-11-17

### Changed
- The helper running on the printer itself (local mode) paces its heavy
  analysis (fine mesh levels 4/5, first-layer check): after ~20 ms of work
  it rests ~20 ms, so Klipper keeps CPU room. Measured on a K1 Max before:
  38 s at 50-55 % CPU for the level 4/5 fit, 24 s for the first-layer
  check, total CPU idle down to 4-9 %. Results unchanged; the Pi/PC helper
  is not paced. Measured on the K1 Max, level 4 mesh with the helper on the printer: time above 45 % CPU 18 s -> 4 s, above 30 % 38 s -> 26 s, lowest total CPU idle 5 % -> 8 %, 12 s longer (331 -> 343 s); Klipper logged no timer errors either way. Some short peaks remain (work between the paced loops).

## [0.5.0] - 2026-11-17

Brings FreeTheBeam up to the development K1 Max's state of 2026-11-17: flow
from one-layer bands, camera-vs-LiDAR benchmarks, calibration runs per build
plate, rescans of weak mesh columns, a primed nozzle after the first-layer
check, the helper service on the printer itself, and the fixes from a
whole-codebase bug hunt.

### Added
- **Flow bands** (`helper/lidar_bands.py`, macro `LIDAR_FLOW_CALIBRATION`,
  experimental): 6 one-layer bands of 14 x 10 mm at 92..112 % flow; the
  flow is the first closed and smooth band, judged by the camera (gaps and
  ridge pattern in a photo at exposure 1000) or by LiDAR strips (bare before
  the purge, printed after; provisional rule). Replaces 0.4.0's flow
  triplets (line width x gap).
- **Methods and benchmarks**: `LIDAR_PA_FLOW_CALIBRATE TESTS=PA|FLOW|PA,FLOW
  PA_METHOD=IR|LIDAR|BOTH FLOW_METHOD=IR|LIDAR|BOTH`. `BOTH` measures with
  the camera and the LiDAR, saves nothing and asks (Fluidd/Mainsail
  `action:prompt`) which result to save: **`LIDAR_PA_SAVE` /
  `LIDAR_FLOW_SAVE METHOD=IR|LIDAR`** (refused for a stale benchmark unless
  `FORCE=1`). Macros `LIDAR_PA_CALIBRATION METHOD=` and
  `LIDAR_FLOW_CALIBRATION METHOD=` (default `BOTH`).
- **`LIDAR_PLATE [NAME=] [RESET_RUNS=1]`**: calibration runs
  (`LIDAR_TWIST_CALIBRATE`, `LIDAR_GRID_CALIBRATE`) are tagged with the
  plate on the bed and meshes use only that plate's runs (untagged older
  runs where it has none). `LIDAR_STATUS` warns when the plate has no runs.
- **Rescan**: a moving mesh column with too few frames (under 30 % of the
  median column, at most 2 columns) is scanned again before the mesh is
  made, instead of a hole filled from its neighbours.
- **Prime after the first-layer scan**: `FIRST_LAYER_SCAN PHASE=after TIP=5
  PRIME=20` refills the oozed tip and lays a purge line in front of the
  objects (else beside or behind them); `_FIRST_LAYER_AFTER` variables
  `prime_tip` / `prime_purge`. The fitted first-layer line ramp is kept per
  filament (`fl_line_ramp`) for parts too small to fit it.
- **Local helper mode**: `lidar_service.py --profile printer` (6 scans, no
  raw files, data folder trimmed to 200 MB) on the printer itself, started
  by `k1max/lidar-start.sh` when `[lidar]` has `service: 127.0.0.1:<port>`
  and the new **`service_local: True`**. Everything but the numpy work runs;
  camera and flow calibrations are refused before printing,
  `LIDAR_PA_CALIBRATE` / `LIDAR_OFFSET_CALIBRATE` use the LiDAR-only
  variants, analysis timeouts are x3 (at most 300 s).
  [install-helper.md](docs/install-helper.md#on-the-printer-itself-local-mode)
- `lidar-start.sh restart` (from `LIDAR_DRIVER`) stops the driver, bridge
  and local service (TERM, KILL after 5 s) and starts them again.
- `_LIDAR_PRINT_CANCEL` puts PA (saved or config) and M221 S100 back after a
  cancelled calibration print.
- **`FIRST_LAYER_BIAS [VALUE=] [CLEAR=1] [PLATE=] [FILAMENT=]`**: the
  first-layer check's LiDAR bias per plate and filament (`fl_bias`), taken
  off before the check reports or learns (white PLA on black smooth PEI read
  ~37 µm low against a contact probe).
  [first-layer.md](docs/first-layer.md#lidar-bias-per-platefilament)
- `LIDAR_STATUS SELFTEST=1` says when a failed self test ran far above the
  plate (the laser reads weak from there): run it at scan height.

### Changed
- `LIDAR_PA_CALIBRATE` with the helper prints only the PA lines
  (`TESTS=PA`, `METHOD=` default IR with the camera, else LIDAR); without
  the helper or in local mode the LiDAR-only PA test as before.
- `FLOW_SAVE=` is gone: `FLOW_METHOD=IR|LIDAR` saves, `BOTH` (the default)
  doesn't. `FLOWS=` is validated (at least 3 rising factors).
- Macros: `LIDAR_PA_FLOW_CALIBRATION` and `LIDAR_TWIST_CALIBRATION` removed
  (use `LIDAR_FLOW_CALIBRATION` / `LIDAR_PA_FLOW_CALIBRATE TESTS=PA,FLOW`
  and `LIDAR_MESH_CALIBRATION AXIS=X|Y`); `LIDAR_MESH_CALIBRATION RESET=1`
  forgets only the current plate's runs.
- The driver's camera switch is polled by its camera thread (never in the
  serve loop); a failed Moonraker query keeps the last value instead of
  switching the camera off; the serial port is locked between requests and
  pictures. The helper's `Middleware` reconnects within one request's
  deadline and accepts `unix:/path`.
- The first-layer check scans at START_PRINT's speed limits (Simple AF's
  `_START_END_PARAMS`, else the `[printer]` section's).

### Fixed (K1 Max bug hunt, 2026-11-16)
- Adaptive meshes of thin or small object areas collapsed to 20 mm in both
  axes and could miss the zero reference; now each axis is widened on its
  own, inside what the LiDAR sees. Non-adaptive meshes with out-of-reach
  objects honour `FALLBACK=1`.
- Helper connection: non-blocking connect (an unreachable helper froze
  Klipper for 3 s), a failure is remembered for 30 s; driver and helper
  replies are framed (glued or stray replies no longer shift later
  answers out of step); stream mode 1 uses frame prefetch too; a slow
  driver command is no longer sent twice by the helper.
- The first-layer check is skipped, not the print aborted, when the helper
  or the driver fails; nothing is learned outside a running print, and the
  print hooks only act in file prints (`_LIDAR_PRINT_SCAN`,
  `_LIDAR_PRINT_END`, `_LIDAR_FLOW_APPLY` check `print_stats.state`).
- `LIDAR_GRID_CALIBRATE` / `LIDAR_TWIST_CALIBRATE` restore the bed heater
  after a failed touch; scans restore the G-code state and switch the laser
  off when their setup fails.
- Bad G-code parameters end as command errors (no Klipper shutdown);
  `MESH_BENCHMARK` checks every method (and `TRUTH`) before the first runs.
- Driver: survives termios errors (USB re-enumeration), re-initialises and
  restores laser, stream, level, exposure, gain and switches the fill light
  off; HTTP camera clients run in threads (an idle client no longer blocks
  LiDAR requests); a lost prefetch frame is retried.
- Helper: LiDAR PA strips belong to their calibration job (never reused
  from an earlier one), at most 16 scans in memory, frames get no reply,
  names stay inside the data folder; the install scripts copy every helper
  module (`lidar_bands.py`) and check them.

### Removed
- **FreeTheBeam is about the LiDAR only**: `klipper/keep_out.py`,
  `klipper/nozzle_wipe.py`, `klipper/twist_touch.py` and
  `k1max/k1max-extras.cfg` are gone (printer-specific extras, not LiDAR:
  keep-out zones, `NOZZLE_WIPE`/`NOZZLE_SCRUB`, True Zero touch,
  `AXIS_TWIST_TOUCH_CALIBRATE`, skew profile loading). Users who want them
  keep their 0.4.0 copies; `lidar.py` still plans around a `[keep_out]`
  object if one is loaded, and `[lidar] touch_wipe_gcode` can name any
  cleaning macro. `k1max/lidar-k1max.cfg` no longer sets
  `touch_wipe_gcode: _TOUCH_NOZZLE_WIPE`; the `_LIDAR_SWITCHES` map no
  longer lists `True_Zero_Touch` and `Nozzle_Deep_Clean`.

### Upgrading
- Helper: re-run `helper/install.sh` (or `host/install.sh --helper`).
- Printer config: take `_LIDAR_PRINT_SCAN`, `_LIDAR_FLOW_APPLY`,
  `_FIRST_LAYER_AFTER`, `_LIDAR_PRINT_END`, `_LIDAR_PRINT_CANCEL`,
  `LIDAR_MESH_CALIBRATION`, `LIDAR_PA_CALIBRATION` and
  `LIDAR_FLOW_CALIBRATION` from `lidar.example.cfg` again;
  `k1max/lidar-k1max.cfg`'s `LIDAR_DRIVER` now passes `PARAMS=restart`.
- Set your plate (`LIDAR_PLATE NAME=...`) before the next
  `LIDAR_MESH_CALIBRATION`; existing runs stay untagged and are used until
  the plate has its own.
- Using the 0.4.0 extras: keep linking your 0.4.0 `keep_out.py`,
  `nozzle_wipe.py`, `twist_touch.py` and including your copy of
  `k1max-extras.cfg`; set `touch_wipe_gcode: _TOUCH_NOZZLE_WIPE` in your
  `[lidar]` again and add the two switches back to `_LIDAR_SWITCHES`.

## [0.4.0] - 2026-11-08

The LiDAR's own camera: a webcam, pressure advance from photos of printed
lines, and the laser offset from photos. Plus module status, stream mode and
exposure that follows the plate. Camera background and results:
[docs/camera.md](docs/camera.md).

### Added
- **`LIDAR_PA_FLOW_CALIBRATE`** (macro `LIDAR_PA_FLOW_CALIBRATION`): one
  print, measured by the module's IR camera (line widths). The bare step
  (exposure, plate photo, bare LiDAR strips) runs inside START_PRINT before
  the purge (`_LIDAR_PRINT_SCAN` -> `LIDAR_PA_FLOW_STEP`); the helper plans
  the G-code (`helper/lidar_pa_flow.py`), takes and analyses the photos
  (`helper/lidar_camera.py`) and writes `pf-<job>.html`.
  - **PA** from the bulge/thinning after speed changes, saved as `lidar_pa`.
    K1 Max, white matte PLA on black smooth PEI: 0.0361 (r² 0.90), in use.
    Needs contrast between filament and plate; on a bright plate the PA
    falls back to LiDAR strips, otherwise nothing is saved.
  - **Flow (experimental, opt-in)**: from the flow lines' width x the gap
    under them. It came out ~4 % low against a printed A/B check (measured
    108.6 %, 104 % looked best), so it is only reported by default;
    `FLOW_SAVE=1` saves it per filament (`lidar_flow`), and the new
    `_LIDAR_FLOW_APPLY` hook applies it as M221 at print start (and remembers
    `last_filament_name`). Without a saved flow the hook sets M221 S100.
- **`LIDAR_OFFSET_CALIBRATE` with the camera**: a 1-layer cross (arms ±7 mm)
  photographed (fill light + laser line at the same pose) and scanned at Z1
  and Z2. The camera must find the cross. When the LiDAR's cross fit works,
  the camera's offsets are saved only if camera and LiDAR agree within 0.15
  mm; when it fails (a thin white 1-layer cross is nearly invisible to the
  LiDAR: the laser light spreads inside the plastic), the camera result is
  saved alone if it is within 1 mm (X and Y) of the current offsets, else
  refused. The console says which ("camera only, the LiDAR couldn't see
  the cross" / "LiDAR within X.. Y.."). On the K1 Max the camera put the X
  offset 0.53 mm from the old LiDAR value; the LiDAR's own point cloud of a
  printed line confirmed ~0.5 mm (camera mapping and LiDAR within 0.09 mm).
- **Camera webcam**: `lidar-direct.py --camera-port N` serves `/` and
  `/snapshot`, only while the camera switch is on (`--camera-switch`,
  default the new `LiDAR_Camera` output pin, `none` = always) and the LiDAR
  has been idle for 10 s; the fill light is off for every LiDAR request.
  `--webcam NAME` enables/disables that Moonraker webcam with the switch.
  `k1max/lidar-start.sh` starts it on port 8081.
- **Exposure per job**: with the helper, every scan, mesh, first-layer check
  and calibration first picks the lowest exposure that sees the whole laser
  line (black smooth PEI needs ~4000, textured PEI 1000), once per print or
  command; the first-layer check's strip width follows the usable line.
- `LIDAR_STATUS`: firmware, serial, module temperature; `SELFTEST=1` (the
  module's laser/light test), `AMBIENT=1` (points with the laser off).
- `LIDAR_STREAM_MODE MODE=0|1` (`lidar-direct.py --stream-mode`): continuous
  capture, ~10.7 instead of ~5 frames/s, its own `LIDAR_TIMING`; off by
  default.
- Module temperature before/after meshes and calibrations (console, and
  `lidar_runs.jsonl` next to `klippy.log`).
- Driver requests `ir_photo`, `set/get_stream_mode`, `get_sensor_temp`,
  `get_module_info`, `get_timings`, `self_test`, `ambient_points`;
  `lidar_serial.py`: `capture_jpeg` (0x56 type 2 only, pipelined 0x57),
  `get_cal_param`, `self_test`, `set/get_stream_mode`, decoded temperature.
- `[lidar] camera:` (default True when `x_dir` is -1): the photo analysis
  assumes the K1 Max mounting; without the helper or the camera
  `LIDAR_PA_CALIBRATE` and `LIDAR_OFFSET_CALIBRATE` keep their LiDAR-only
  prints. `LIDAR_SETUP_CHECK` reports the camera state.
- Tests: driver camera/stream/status requests against the fake module,
  `klipper/tests/test_pa_flow.py` (calibration steps, flow opt-in, placement,
  exposure per job, camera dispatch), `test_flow_apply.py`,
  `test_reduce.py`, `test_cross_lidar.py`; helper `test_pa_flow_plan.py`,
  `test_camera.py` and `test_service_pf.py` on photos from the K1 Max
  (`helper/tests/fixtures/camera/`; need numpy + PIL, CI installs them).

### Changed
- `LIDAR_PA_CALIBRATE` runs `LIDAR_PA_FLOW_CALIBRATE` when the helper and the
  camera are available (same parameters; X=/Y= mean the new layout).
- Scan rows are reduced by the **median** per 0.05 mm bin instead of the
  mean (a stray point from room light or gloss no longer pulls a bin).
- `cross_fit` (LiDAR offset cross) accepts arms that read low: thin white
  lines show ~0.1 of 0.2 mm (threshold 0.25 instead of 0.5 x the height).
- The test prints (PA, PA/flow, offset cross, Creality pattern) no longer
  need the printer homed before they start; START_PRINT homes.
- The driver refuses 0x58 (watchdog time, written to flash) and 0xAB.
- The helper's install scripts copy `lidar_camera.py` and `lidar_pa_flow.py`
  and warn when numpy/PIL are missing (only the camera calibrations need
  them).

### Fixed
- The plugin reconnects once when the driver was restarted since the last
  request (broken pipe) instead of failing the command.

### Known issues
- Camera flow is ~4 % low (opt-in only); camera calibrations tested on one
  plate and one filament.
- Stop-mode `LIDAR_SCAN` measures the exposure before moving to the scan XY;
  `LIDAR_PA_FLOW_STEP` PHOTOS/ANALYZE don't refuse when BARE never ran; the
  first-layer strip width assumes the usable line is centred; the LiDAR PA
  fallback hides its reason and accepts 4 lines / r² 0.5; old plain-number
  `lidar_flow` entries aren't clamped; `FLOWS=` isn't validated; an error in
  a step aborts the print without END_PRINT.
- The LiDAR reads thin translucent lines and single layers low (laser light
  spreads in the plastic): first-layer thickness of thin white PLA reads
  low, which is why PA and flow use the camera.

### Upgrading
- Helper: re-run `helper/install.sh` (or `host/install.sh --helper`) and
  `apt install python3-numpy python3-pil` for the camera calibrations.
- Printer config: add `_LIDAR_FLOW_APPLY {rawparams}` to START_PRINT next
  to `_FIRST_LAYER_OFFSET`, and the new `_LIDAR_PRINT_SCAN`,
  `LIDAR_PA_FLOW_CALIBRATION` and (optional) `[output_pin LiDAR_Camera]`
  from `lidar.example.cfg`.
- Run `LIDAR_TIMING` again if you switch `LIDAR_STREAM_MODE`.

## [0.3.2] - 2026-11-02

### Fixed
- **Switch macros on mainline Klipper.** `_LIDAR_START_PRINT_MESH`,
  `_LIDAR_PRINT_SCAN` and `_FIRST_LAYER_OFFSET` in `lidar.example.cfg` read
  the `[output_pin]` switches unguarded, so without virtual pins (mainline
  Klipper) they stopped with an undefined-object error. Without a pin they
  now read the saved variable (`sw_lidar_mesh`, `sw_first_layer_check`,
  `sw_first_layer_learn`; set with `SAVE_VARIABLE`), off when unset.
  Offline test: `klipper/tests/test_example_macros.py` renders the macros
  with jinja2 (CI installs it; the test skips without it).

## [0.3.1] - 2026-11-02

### Fixed
- **First-layer check read the middle of the area too thin.** The plate's
  change between the two scans can be bowl-shaped (40-60 um, middle lower,
  seen on the bare plate between the pads of 9-pad test prints on the K1
  Max), and only a plane was taken off, so parts in the middle read 25-38 um
  thinner than they were. Gaps inside an object's outline now count as bare
  plate too, and with bare plate in all four quarters of the objects' area
  a quadratic surface comes off instead (console: "curved by N um"; report:
  `drift.surface`, `drift.bowl`). A single solid part keeps the plane.
  Re-analysed test prints: pad spread 16-23 -> 6-8 um rms, median 0.192 ->
  0.204 mm for 0.200. Learned Z offsets (`First_Layer_Learn`) from before
  may carry the old error: clear `fl_zoffset` to let them learn again.

### Added
- `FIRST_LAYER_SCAN STRIP_SHIFT=` (test option): moves the scan strips
  sideways, to tell the laser line's own errors from the plate's.

## [0.3.0] - 2026-11-02

Support for any Cartesian/CoreXY Klipper printer with the module mounted on
the toolhead. The K1 Max behaves as before (offline regression tests) once
its settings are in its config, see **Upgrading** below.

### Added
- **Laser area from the printer**: meshes and calibrations use the travel
  limits shifted by the laser offset instead of K1 Max constants; optional
  `mesh_min` / `mesh_max` narrow it, `twist_y` / `ytwist_x` place the
  calibration lines, `mesh_max_count` limits mesh points.
- **Touch methods** (`touch:` in `[lidar]`): `load_cell` (Kalico load cells,
  as before), `probe` (any probe, moved over the spot), `gcode` (your own
  nozzle-touch command, contact Z from `touch_result: object:key`), `none`.
  `touch_temp` and `touch_wipe_gcode` replace the Simple AF macro lookups.
- `LIDAR_SETUP_CHECK`: driver, offsets, timing, service, reachable area and
  touch method, with what is missing.
- `host/`: systemd unit, udev rule and installer for the driver on a Linux
  Klipper host; `--helper` also installs the helper on the same host
  (`lidar-helper`, 127.0.0.1:7132; a K1's `k1-lidar` service on the same
  computer is left alone).
- `lidar_service.py --socket`: the helper talks to the driver's unix socket
  directly (no bridge) when both run on one host.
- Printer configs: `config/generic.cfg` (every option), `config/ender3v3se.cfg`,
  `k1max/lidar-k1max.cfg`; guide [install-other-printer](docs/install-other-printer.md).
- Tests: laser area, calibration defaults, touch methods, setup check, the
  helper's socket mode (`klipper/tests/test_any_printer.py`,
  `helper/tests/`).

### Changed
- `data_dir` / `gcode_dir` default to Klipper's `[virtual_sdcard] path`
  (`.../gcodes` and `.../lidar`); the K1 paths are the fallback.
- `klipper/lidar.example.cfg` is printer-neutral; the K1's `[lidar]`,
  `LIDAR_DRIVER` and shell command moved to `k1max/lidar-k1max.cfg`.
- `MESH_BENCHMARK`'s default area is the laser area, narrowed to where the
  probe reaches when `probe` is one of the methods (K1 Max: X5-270
  Y18.8-265, was X20-265 Y25-265); it checks the touch method before the
  first mesh.
- The pressure advance, offset and Creality test prints keep the K1 Max
  positions where they fit and are centred in the laser area elsewhere;
  every position is checked against the travel before anything starts.
- Probe touches start 2 mm above the probe's trigger height (load cells and
  `gcode`: 2 mm above the bed, as before); probe-mode calibration lines stay
  where the probe can reach.
- Levels 4-5 extend the area on the side the laser line looks past (right
  on a K1 Max, left when the laser sits right of the nozzle).
- `LIDAR_SETUP_CHECK` also reports `zero_reference_position`.
- Zero reference fallback: the laser area's centre (was the K1's 153, 173.3).

### Fixed
- Moving-scan meshes on mainline Klipper (`chelper` was imported the
  Kalico way only).

### Upgrading (K1 Max)
Add `k1max/lidar-k1max.cfg` (or its `mesh_min`, `mesh_max`, `twist_y`,
`ytwist_x`, `touch`, `touch_temp`, `touch_wipe_gcode` lines) to your config.
Without them meshes would use the whole travel, into the keep-out zones at
the back.

## [0.2.0] - 2026-11-02

### Added
- **LiDAR bed mesh** `LIDAR_BED_MESH`, levels 1-5 (quick 7x7 in ~20 s up to
  30x30 fitted to nozzle touches), `ADAPTIVE=1` for the printed objects,
  `FALLBACK=1` to fall back to the probe inside START_PRINT. Moving scans
  placed with Klipper's trapq; skew-aware reach checks.
- **Mesh calibration against the nozzle**: `LIDAR_TWIST_CALIBRATE` (X-beam
  twist, error along Y) and `LIDAR_GRID_CALIBRATE` (whole grid, after Axis
  Twist Mesh by sterling5241). Drift-robust fits, the bed heater off only per
  touch, runs stored per bed temperature and averaged.
- `MESH_COMPARE` and `MESH_BENCHMARK` (every method judged by a nozzle-touch
  grid, HTML report on the helper).
- **First-layer check** `FIRST_LAYER_SCAN`: bare plate before the print, first
  layer at layer 2, thickness map and per-object values, HTML report on the
  helper; optional Z offset learning per filament (`First_Layer_Learn`).
- `SKEW_SCAN` / `SKEW_CALIBRATE`: XY skew from a printed square, scanned
  twice and turned between the scans, no calipers.
- **K1 Max extras**, all in use on the development printer:
  `keep_out.py` (keep-out zones), `nozzle_wipe.py` (`NOZZLE_WIPE`,
  `NOZZLE_SCRUB`), `twist_touch.py` (`AXIS_TWIST_TOUCH_CALIBRATE`: probe and
  LiDAR twist from the same nozzle touches), True Zero touch macros and skew
  profile loading in `k1max/k1max-extras.cfg`.
- [What has been tested](docs/tested.md), with dates and results.
- Example config: switches (kept across restarts), saved PA restored at
  boot, print hooks (`_LIDAR_PRINT_START`,
  `_LIDAR_START_PRINT_MESH`, `_FIRST_LAYER_OFFSET`, `_FIRST_LAYER_AFTER`,
  `_LIDAR_PRINT_END`, `_LIDAR_PRINT_CANCEL`), `LIDAR_MESH`,
  `LIDAR_MESH_CALIBRATION`, `LIDAR_TWIST_CALIBRATION`, `MESH_BENCHMARK_RUN`.
- Docs: [command reference](docs/commands.md), [bed mesh](docs/bed-mesh.md),
  [first-layer check](docs/first-layer.md).
- `lidar-direct.py --version`; `LIDAR_STATUS` reports the version.
- Offline tests for the grid calibration and the nozzle wipe
  (`klipper/tests/`), CI on GitHub Actions, issue and pull request
  templates, CONTRIBUTING and SECURITY.

### Changed
- The open driver is now the default: `lidar-start.sh` starts
  `lidar-direct.py` unless `lidar_driver = 'middleware'` is saved; Creality's
  middleware is an explicit fallback only. `LIDAR_DRIVER` defaults to
  `direct`.
- Helper `install.sh` restarts the service, so re-running it after an update
  loads the new code.
- README and docs rewritten in a more formal tone.

### Fixed
- `CREALITY_PA_TEST` in the example config was missing its command line.

## [0.1.0] - 2026-10-13

First public release.

- Open driver for the Creality LiDAR module: serial protocol, authentication,
  init, frame streaming with `CLOCK_MONOTONIC_RAW` time stamps, the
  middleware's JSON socket API; refuses commands that damage or hang the
  module.
- Klipper/Kalico plugin: `LIDAR_SCAN` (dwell scans locked to the frame
  clock), `LIDAR_TIMING`, LiDAR pressure advance calibration,
  `LIDAR_OFFSET_CALIBRATE`, Creality's PA pattern.
- Helper service for a second computer, K1 Max boot script, protocol, pinout
  and install docs, offline tests with a fake module.

[Unreleased]: https://github.com/PainfulDirt/FreeTheBeam/compare/v1.1.0...HEAD
[1.1.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v1.0.0...v1.1.0
[1.0.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.7.0...v1.0.0
[0.7.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.6.0...v0.7.0
[0.6.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.5.2...v0.6.0
[0.5.2]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.5.1...v0.5.2
[0.5.1]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.5.0...v0.5.1
[0.5.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.3.2...v0.4.0
[0.3.2]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.3.1...v0.3.2
[0.3.1]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.3.0...v0.3.1
[0.3.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/PainfulDirt/FreeTheBeam/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/PainfulDirt/FreeTheBeam/releases/tag/v0.1.0
