# G-code command reference

Commands registered by `klipper/lidar.py`. The authoritative, complete
parameter list is the comment block at the top of that file; this page is
the overview. Numbers in the descriptions are a K1 Max's; the defaults
are in the options table below.

**Needs** column: *service* = the helper service (`service:` in `[lidar]`,
see [install-helper.md](install-helper.md)); *touch* = a touch method
(`touch:` in `[lidar]`, below); *homed* = `G28` first.

## Status and timing

| Command | What it does | Needs |
|---|---|---|
| `LIDAR_STATUS [SELFTEST=1] [AMBIENT=1]` | Checks that the driver answers; prints the module's firmware, serial and temperature (with lidar-direct.py 0.7.0 also its status, laser and fill-light state, and a warning from 70 °C, 5 °C under the module's own 75 °C limit), a warning when another module is connected or the module's own calibration changed since `LIDAR_OFFSET_CALIBRATE` (`lidar_module`), the version, offsets, where the work runs (helper, the service on the printer itself, or the plugin), the scans in memory and the plate (`LIDAR_PLATE`; a warning when it has no calibration runs). `SELFTEST=1`: the module's laser/fill-light brightness test (run it at scan height over the plate: from far above, the laser reads weak; a failed test says so). `AMBIENT=1`: points found with the laser off (room light read as a line). | |
| `LIDAR_STREAM_MODE [MODE=0\|1]` | `MODE=1`: the module captures continuously (~10.7 instead of ~5 frames/s, frames ~0.1 s older); saved as `lidar_stream_mode`, each mode has its own `LIDAR_TIMING`. Not the default: on the K1 Max dwell scans got only ~15 % faster and meshes ~12 µm rms noisier. | lidar-direct.py 0.4.0 |
| `LIDAR_SETUP_CHECK` | What this printer's setup can do: driver, offsets measured or not, timing, service, the area the LiDAR reaches (levels 1-3 and 4-5), `zero_reference_position`, the touch method, skew/keep-out; ends with what is missing. | |
| `LIDAR_TREND` | Makes the trend page on the helper (`trend.html` in its data folder, mode 0640): the saved `lidar_*` / `fl_*` variables as a snapshot (at most 256 kB sent; `lidar_timing` and the largest values are left out first, then the mesh), charts of the offsets, the zero distance and the first-layer bias over time, the pre-flight module temperature and coverage, the latest records of each print check, and the active mesh. `LIDAR_PREFLIGHT` updates it too. Refused by a service on the printer itself. | helper |
| `LIDAR_TIMING [Z=3] [DZ=1.5] [SPEED=5] [CYCLES=15] [LEVELS=0,1] [APPLY=1]` | Measures the frame period and the time window a frame covers (slow Z moves over a flat plate) and saves them as `lidar_timing` for dwell scans. Run once per driver. With lidar-direct.py 0.7.0 it measures from when a frame's reply starts (`t0`, saved as a fifth element `"t0"`), which doesn't depend on how many points the frame has. | service, homed |

## Scanning

| Command | What it does | Needs |
|---|---|---|
| `LIDAR_SCAN NAME= X= Y0= Y1= [STEP=0.4] [Z=3] [MODE=dwell\|stop] [CAPTURES=3]` | Scans a strip; X/Y are where the laser looks, one profile per Y row. `NAME`: `A-Z a-z 0-9 _ . -`, no leading dot. Sets `last_result` (rows, line-centre height, module temperature). `dwell`: one frame per row, rows locked to the frame clock (~0.2 s per row). `stop`: stop and average `CAPTURES` frames per row (~1.3 s per row). | homed; service for dwell |

## Bed mesh

See [bed-mesh.md](bed-mesh.md).

| Command | What it does | Needs |
|---|---|---|
| `LIDAR_BED_MESH [LEVEL=1-5 \| MODE=quick\|fast\|normal\|fine\|ultimate] [ADAPTIVE=0] [PROFILE=lidar] [FALLBACK=0]` | Bed mesh with the LiDAR. Levels 1-3 sample along columns while moving (or standing, `MOTION=dwell`), 4 scans strips with the whole laser line, 5 adds a 5x5 grid of nozzle touches. A moving column that got too few frames (a Wi-Fi or USB hiccup: under 30 % of the median column, at most 2 columns) is scanned again before the mesh is made. `ADAPTIVE=1` meshes only the printed objects (at least 20 mm a side, inside what the LiDAR sees, the zero reference included). `FALLBACK=1` runs `BED_MESH_CALIBRATE` instead of failing (also when the objects reach past the LiDAR's area); a failed mesh leaves the mesh that was active before. Uses the calibration runs of the current plate (`LIDAR_PLATE`). With `First_Layer_Learn` on: the plate's learned first-layer map taken off ([first-layer.md](first-layer.md#learned-correction-map-per-plate)). | service, homed; touch for level 5 |
| `LIDAR_TWIST_CALIBRATE [AXIS=X\|Y] [POINTS=] [PASSES=2] [APPLY=1]` | The LiDAR against nozzle touches on a line: `AXIS=X` the X-beam twist (`lidar_twist`), `AXIS=Y` the error along Y (`lidar_ytwist`). | service, homed, touch |
| `LIDAR_GRID_CALIBRATE [COUNT=7,5] [PASSES=2] [TOLERANCE=0.010] [APPLY=1]` | Nozzle taps (3 agreeing) and the LiDAR on every grid point; X curve and Y curve saved, the rest reported (`lidar_grid`). Method after [Axis Twist Mesh](https://github.com/sterling5241/axis-mesh). Runs are tagged with the current plate. | service, homed, touch |
| `LIDAR_PLATE [NAME=] [RESET_RUNS=1]` | Which build plate is on the bed (`NAME=`: 1-32 of a-z, 0-9, `_`, e.g. `black_pei`; saved as `lidar_plate`). Calibration runs (`LIDAR_TWIST_CALIBRATE`, `LIDAR_GRID_CALIBRATE`) are tagged with it and meshes use only its runs: runs made before plates were tagged are used where the plate has none, other plates' never. Without parameters it lists the plates and their runs (bed temperatures, count, newest). `RESET_RUNS=1` forgets the current plate's runs and the untagged ones, the other plates' stay (all runs when no plate is set; `LIDAR_MESH_CALIBRATION RESET=1`). Set the plate before calibrating a new one. | |
| `LIDAR_XY_CHECK [MOTOR=A\|B\|BOTH] [STEP=3] [REVERSE=12] [KEEP=0]` | How evenly each X/Y motor moves the head, from photos of the empty plate: bad spots of a belt, a pulley out of true, the difference between arriving from the two sides. Reports only. [Details](camera.md#checking-the-xy-belts-lidar_xy_check). | service with numpy + PIL (not local mode), camera, homed, active mesh, empty textured plate |
| `MESH_COMPARE A=<profile> [B=<profile>\|active] [STEP=10]` | A - B over the overlap: offset, plane, rms/max, worst points, provenance of each profile. | |
| `MESH_BENCHMARK [METHODS=probe,1,2,3,4,5,repeat2] [TRUTH=6]` | Runs several mesh methods on one area and judges them against a TRUTH x TRUTH grid of nozzle touches; JSON + HTML report on the helper. | service, homed, touch |

## First layer

See [first-layer.md](first-layer.md).

| Command | What it does | Needs |
|---|---|---|
| `FIRST_LAYER_SCAN PHASE=before\|after\|cancel` | `before`: scans the bare plate under the print's objects. `after` (at layer 2, or `FINAL=1` from END_PRINT): pauses, scans the same rows, reports the real first-layer thickness, then primes the nozzle (`TIP=5` mm to refill it, a `PRIME=20` mm purge line in front of the objects, else beside or behind them; `TIP=0 PRIME=0` = none) and resumes. The fitted line ramp is kept per filament (`fl_line_ramp`) for parts too small to fit it. `cancel`: forgets the pending check. When the helper or the driver fails the print goes on without the check. Per object a verdict (failed / borderline / ok), and a `raised:` line for plastic far above the layer (report only); with the `First_Layer_Action` switch on, failed objects are excluded and the print pauses when none would be left or nothing stuck ([details](first-layer.md#verdict-per-object)). `PRINT_MIN=x,y PRINT_MAX=x,y` (the slicer's whole first layer): the prime keeps off brim and skirt. | service, `[exclude_object]` |
| `FIRST_LAYER_BIAS [VALUE=] [CLEAR=1] [PLATE=] [FILAMENT=]` | The first-layer check's LiDAR bias (LiDAR minus true height, mm, at most ±0.15) per plate and filament, taken off before the check reports or learns ([first-layer.md](first-layer.md#lidar-bias-per-platefilament)). `VALUE=` sets it for the current plate (`LIDAR_PLATE`) and the last filament (`last_filament_name`), `PLATE=` / `FILAMENT=` choose others, `CLEAR=1` removes it, no parameters: lists all. | a plate set |

## Print checks

Optional LiDAR steps around a print. The hooks that run them are in
`lidar.example.cfg`, each behind a switch that is off by default.

| Command | What it does | Needs |
|---|---|---|
| `LIDAR_PREFLIGHT [PLATE=] [FILAMENT_NAME=] [FILAMENT_TYPE=] [FIRST_LAYER_HEIGHT=] [NOZZLE=]` | Checks the LiDAR before a print, in this order: the service answers a ping (3 s), the module answers with a temperature of 5-80 °C (5-75 °C, the module's own limit, with lidar-direct.py 0.7.0; another module or a changed module calibration since `LIDAR_OFFSET_CALIBRATE` is a warning, not a failure), and when homed: the laser over `zero_reference_position` (without one: the centre of the laser's area) at `scan_z`, the module's self test, and the laser line at least 80% seen at the job's exposure (points / 1520). A move the travel or a keep-out zone refuses is skipped, not failed. Never raises: the result is `printer.lidar.preflight_ok` / `preflight_reason` for 3 h; `_LIDAR_PREFLIGHT` and the other hooks skip their LiDAR steps when it is False (the mesh uses the probe). A failure also calls the notify macro (`notify_macro`). Keeps the parameters as the print's job context (plate for later steps; `PLATE=` else `lidar_plate`). Each run is a record for the trend page (`trend_log`). | |
| `LIDAR_SOAK [BED_TEMP=] [SPOTS="x,y;..."] [INTERVAL=40] [THRESHOLD=0.012] [SETTLED=2] [MAX_CHECKS=18] [FALLBACK=0]` | Waits until a heated bed stops moving: the laser at `scan_z` over the Z home spot (`zero_reference_position`, else the laser area's centre) and the mesh area's corners inset 15/10 mm (`[bed_mesh]` mesh_min/mesh_max, else the laser's area), or `SPOTS=` (the first one the home spot), 5 frames each, a check every `INTERVAL` s (at most 600). A check's change is the largest movement of a spot against the home spot (a drift of all spots alike cancels); `SETTLED` checks in a row under `THRESHOLD` mm end it, else `MAX_CHECKS` (at most 60). `BED_TEMP=` heats with M190 first. Corners the travel or a keep-out zone refuses are left out. When the LiDAR can't soak (pre-flight failed, the home spot refused or not homed, no points at it, an error) `soak_fallback_gcode` runs instead, or with `FALLBACK=0` / without it only `printer.lidar.soak_failed` is set. Never raises. Each check is a trend record. | homed |
| `LIDAR_PURGE_CHECK PRINT_MIN=x,y PRINT_MAX=x,y [HEIGHT=] [APPLY=1] [FALLBACK="..."]` | Prints a 20x12 mm purge patch with `_LIDAR_PURGE_PATCH` 8 mm beside the first layer (in front, else left, right, behind; where the nozzle, the prime line 3 mm in front of it and the laser all reach and no keep-out zone is crossed), scans a strip through it before and after (bed mesh off, 1 mm rows, 8 mm of bare plate at each end) and reports its thickness against `HEIGHT` (else the job's `FIRST_LAYER_HEIGHT`), minus the LiDAR bias of the `LIDAR_PLATE` plate and the filament (`FIRST_LAYER_BIAS`). The difference is how far the Z offset is off; over 0.15 mm it is called a bad reading. `APPLY=1` also adjusts the Z offset by it, clamped to ±0.05 mm, for this print (`SET_GCODE_OFFSET Z_ADJUST`). When the patch can't be printed (no room, no service, no `_LIDAR_PURGE_PATCH`, a failed pre-flight, not homed, no height) the `FALLBACK=` G-code runs instead (your line purge; none without it). Once the patch is printed a failed measurement changes nothing. Never raises. Each run is a trend record. | service, homed |
| `LIDAR_LAYER_CHECK [LAYER=]` | In a print (state printing): retracts 1 mm, turns the bed mesh off and scans one strip along Y through the middle of every object `exclude_object` has not excluded (2 mm in from its Y ends, rows 3 mm apart, at least 5 rows, at most 60 s of rows in all; strips the travel or a keep-out zone refuses are skipped), then goes back and goes on. The top's height comes from the LiDAR distance with the nozzle on the plate (`lidar_zero_log`, from `LIDAR_TWIST_CALIBRATE`); an object is LOW when its median is over 0.8 mm (0.3 + 0.5) below the nozzle's Z, HIGH when over 0.3 mm above it. Report only: console, `notify_macro` (warn) for LOW/HIGH, a trend record; no pause, no exclusion. Skipped after a failed pre-flight. Never raises. | service, homed |
| `LIDAR_PLATE_CHECK [PLATE=] [THRESHOLD=0.10] [ABORT=1]` | Something lying on the plate, from this job's LiDAR scans (the mesh's and the first-layer check's bare-plate scans; no new scan): per scan row a straight line is fitted, and two neighbouring 1 mm groups more than `THRESHOLD` mm (0.03-1.0) above it, or one with a neighbour in the next row, count as debris (a dent never does). Debris in a print: a pause, or with `ABORT=1` (`_LIDAR_PRINT_SCAN` in START_PRINT) a command error that stops START_PRINT; it also calls the notify macro. Clear: one console line. It also compares the laser exposure this job needed with the one learned for the plate (`PLATE=`, else the job's / `LIDAR_PLATE`'s): 4x more or less says "a different plate on the bed?"; a clear check updates the learned value (`lidar_plate_refl`, a geometric mean weighted 0.7 old / 0.3 new). Skipped (one line, never an error) without a service, after a failed pre-flight, or without LiDAR scans in this job. Sets `printer.lidar.plate_clear`. | service |

## Filament card (`filament_store.py`)

Values saved per filament and nozzle (key `<name>|<nozzle>`, e.g.
`PLA_Matte|0.4`; the slicer's name with spaces as `_`, quotes removed, else
the type): flow, learned Z offset, line ramp, LiDAR bias, PA. The nozzle is
`FILAMENT_APPLY NOZZLE=`, else the saved variable `nozzle_diameter`, else
0.4. Keys saved by 0.6.0 (no nozzle) count as the 0.4 nozzle's: read when
the new key has no value, never written. A filament without its own value
finds one through an alias, then without a trailing ` vN` (`PLA Matte v2`
uses `PLA Matte`'s), with the same nozzle. `lidar.py` works without the
plugin (exact keys, and the old keys on 0.4, only).

| Command | What it does | Needs |
|---|---|---|
| `FILAMENT_APPLY NAME= [TYPE=] [NOZZLE=] [CLEAR=1]` | START_PRINT's filament step: `M221` (100 / the saved flow, kept within 0.8-1.2; always set, 100 in the calibration print), `SET_GCODE_OFFSET Z` (the learned offset, kept within ±0.15 mm, with `First_Layer_Learn` on, else 0), `SET_PRESSURE_ADVANCE` with the saved PA, `last_filament_name` (the full key). One console line per value (a clamped value says "clamped from"); a G-code line that fails is answered with `!!` and the rest still runs. `NOZZLE=`: the nozzle diameter (0.1-2.0; empty or not understood: the saved `nozzle_diameter`, else 0.4). `CLEAR=1` forgets this print's filament, nozzle and PA (no G-code). | `[filament_store]`, `[save_variables]` |
| `FILAMENT_STATUS [NAME=] [NOZZLE=]` | Every filament and nozzle with its saved values (old keys as "name (0.4, old key)") and the aliases, only one nozzle's with `NOZZLE=`, or what START_PRINT would use for one filament and from where. | |
| `FILAMENT_STORE_EXPORT` | Writes PA, flow and Z offset per `<name>\|<nozzle>` as JSON (`{"version": 1, "exported", "filaments": {key: {"pa", "flow", "z_offset"}}}`, flow and Z offset clamped as applied) to `export_path` (`[filament_store]`, default `filament_store_export.json` next to `printer.cfg`), e.g. for a script that writes slicer presets. | |
| `FILAMENT_ALIAS NAME= TO=` / `NAME= REMOVE=1` | Let a filament use another one's saved values (`filament_alias`). | |

## Calibration prints

| Command | What it does | Needs |
|---|---|---|
| `LIDAR_PA_CALIBRATE EXTRUDER_TEMP= BED_TEMP= [METHOD=IR\|LIDAR\|BOTH] [PA_START=0] [PA_STEP=0.01] [LINES=9] [X=130] [Y=100]` | With the helper (not in local mode): `LIDAR_PA_FLOW_CALIBRATE TESTS=PA PA_METHOD=<METHOD>` (default IR with the camera on, else LIDAR). Otherwise writes the LiDAR pressure advance test as a print and starts it: bare-plate scan inside START_PRINT, test lines, cool down, scan, analysis. Saves the result per filament (`filament_pa`). | `_LIDAR_PRINT_SCAN` in START_PRINT |
| `LIDAR_PA_FLOW_CALIBRATE [TESTS=PA,FLOW] [PA_METHOD=IR] [FLOW_METHOD=BOTH] EXTRUDER_TEMP= [BED_TEMP=60] [FILAMENT_NAME=] [FILAMENT_TYPE=] [X=100] [Y=35] [PA_START=0] [PA_STEP=0.01] [FLOWS=0.92,0.96,1.00,1.04,1.08,1.12] [SPEED=40]` | One print with PA lines and/or flow bands. PA: 9 lines, from line widths at speed changes (camera, `IR`) or the lines' cross-sections in LiDAR strips (`LIDAR`). Flow (**experimental**): 6 one-layer bands at 92..112 %, the first closed and smooth one, judged by the camera (gaps and ridge pattern) or LiDAR strips (bare before, printed after; provisional rule). `BOTH` measures both ways, saves nothing and asks (Fluidd/Mainsail prompt) which to save; `IR`/`LIDAR` saves `filament_pa` / `lidar_flow` (per filament) directly. Bare step inside START_PRINT (`LIDAR_PA_FLOW_STEP`). [Details](camera.md). | service with numpy + PIL (not local mode), camera for `IR`, `_LIDAR_PRINT_SCAN` in START_PRINT |
| `LIDAR_PA_SAVE METHOD=IR\|LIDAR [FORCE=1]`, `LIDAR_FLOW_SAVE METHOD=IR\|LIDAR [FORCE=1]` | Save the PA / the flow of the last benchmark (`BOTH`) by that method. Refused unless `FORCE=1` when a later calibration saved that value directly, when it was already saved from this benchmark, or when the benchmark was for another filament than the last printed one; the prompt comes back with what is still unsaved. | a benchmark |
| `LIDAR_PA_FLOW_STEP STEP=BARE\|PHOTOS\|ANALYZE` | Internal steps of that print (only inside `lidar_pa_flow_test.gcode`). | |
| `LIDAR_PA_ANALYZE BASE= SCAN= [APPLY=1]` | Analyses a PA test scan against its bare-plate scan. | |
| `LIDAR_PA_CREALITY EXTRUDER_TEMP= BED_TEMP= [X=170] [Y=60]` | Prints Creality's PA pattern (20 values), read by eye. | |
| `LIDAR_OFFSET_CALIBRATE EXTRUDER_TEMP= BED_TEMP= [X=150] [Y=150] [Z1=3] [Z2=5] [APPLY=1]` | Prints a small cross and measures where the laser looks (X/Y offset and its change per mm of Z). With the helper and the camera: a 1-layer cross photographed and scanned at both heights, saved from the camera when camera and LiDAR agree within 0.15 mm, or, when the LiDAR can't see the thin cross, when the camera is within 1 mm of the current offsets. Saved in `variables.cfg`, overrides `[lidar]`. | |
| `SKEW_SCAN NAME= ROT= [X0= Y0= X1= Y1=]` | Scans a printed square; scan it twice, turned ~90° between the scans. | service, homed |
| `SKEW_CALIBRATE NAMES=a,b [APPLY=1]` | XY skew from two `SKEW_SCAN`s, without calipers; `APPLY=1` sets it via `[skew_correction]`. | service |

## Macros in `lidar.example.cfg`

| Macro | Wraps |
|---|---|
| `LIDAR_DRIVER [DRIVER=direct\|middleware]` | restarts the driver, the bridge and the local service (`k1max/lidar-start.sh restart`) |
| `LIDAR_MESH [LEVEL=]` | `LIDAR_BED_MESH` at a default level |
| `LIDAR_MESH_CALIBRATION [GRID=7,5 \| AXIS=X\|Y] [BED_TEMPS=60,70,100] [RESET=1]` | X twist + Y line (or a grid, or one line), optionally at several bed temperatures; `RESET=1` = `LIDAR_PLATE RESET_RUNS=1` (replaces 0.4.0's `LIDAR_TWIST_CALIBRATION`) |
| `MESH_BENCHMARK_RUN [BED_TEMP=70] [SOAK=10]` | heat, soak, `MESH_BENCHMARK` |
| `LIDAR_XY_CHECK_RUN [MOTOR=A\|B\|BOTH]` | home, `LIDAR_MESH LEVEL=1`, `LIDAR_XY_CHECK` (~11 min per motor on a K1 Max) |
| `LIDAR_PA_CALIBRATION [METHOD=IR\|LIDAR\|BOTH]`, `LIDAR_FLOW_CALIBRATION [METHOD=BOTH\|IR\|LIDAR]`, `LIDAR_OFFSET_CALIBRATION`, `CREALITY_PA_TEST` | the calibration prints with default temperatures (PA/flow: FILAMENT_NAME defaults to the last printed filament; replace 0.4.0's `LIDAR_PA_FLOW_CALIBRATION`) |
| `_LIDAR_SWITCHES` (+ restore/save delayed G-code) | keeps the switches across restarts |
| `_LIDAR_PRINT_START`, `_LIDAR_PREFLIGHT`, `_LIDAR_SOAK`, `_LIDAR_START_PRINT_MESH`, `_LIDAR_PRINT_SCAN`, `_LIDAR_PURGE`, `_FIRST_LAYER_AFTER`, `_LIDAR_LAYER_CHECK`, `_LIDAR_PRINT_END`, `_LIDAR_PRINT_CANCEL` | hooks for your START_PRINT, layer change, END_PRINT and CANCEL_PRINT (`_LIDAR_PREFLIGHT {rawparams}`: `LIDAR_PREFLIGHT` when a LiDAR switch in its `variable_switches` is on) |
| `_LIDAR_PURGE_PATCH X= Y= [W=20] [D=12] [HEIGHT=0.2]` | the patch `LIDAR_PURGE_CHECK` prints: a prime line 3 mm in front, then rows `variable_spacing` (0.45) mm apart at `variable_speed` (20) mm/s |
| `_FIRST_LAYER_OFFSET`, `_LIDAR_FLOW_APPLY` | 0.5's hooks, now wrappers of `FILAMENT_APPLY` |

## `[lidar]` options

Full list with comments: [`config/generic.cfg`](../config/generic.cfg).

| Option | Default | What |
|---|---|---|
| `x_offset`, `y_offset`, `offset_z`, `x_per_z`, `y_per_z` | -36, -21.2, 3, 0, 0 | where the laser line centre is relative to the nozzle (`LIDAR_OFFSET_CALIBRATE` saves measured values, which win) |
| `x_dir` | -1 | the profile runs towards printer -X (-1) or +X (1) |
| `scan_z` | 3 | nozzle height for scans |
| `service` | none | `host:port` of the helper service |
| `service_local` | False | True: the service runs on the printer itself without numpy (K1 Max local mode, [install-helper.md](install-helper.md#on-the-printer-itself-local-mode)): camera and flow-band calibrations refused, analysis timeouts x3 |
| `mesh_min`, `mesh_max` | none | narrow the laser area (default: what the laser reaches within the travel) |
| `twist_y`, `ytwist_x` | area Y centre; 1/3 and 2/3 of its X | `LIDAR_TWIST_CALIBRATE` lines |
| `mesh_max_count` | 30 | most mesh points per axis |
| `touch` | auto | `load_cell`, `probe`, `gcode` or `none`; auto: load_cell, else probe, else none |
| `touch_gcode`, `touch_result` | `NOZZLE_TOUCH`, none | `touch: gcode`: the command, and the status value `object:key` with the contact Z |
| `touch_temp`, `touch_wipe_gcode` | 150, none | nozzle temperature for touches (a hotter nozzle is waited for until it has cooled to it); cleaning command before them |
| `data_dir`, `gcode_dir` | next to `[virtual_sdcard] path` | where scans and generated test prints go |
| `dwell_settle`, `dwell_margin` | 0.05, 0.015 | dwell scan timing (K1 Max: 0.03, 0.01) |
| `camera` | True when `x_dir` is -1 | camera calibrations with the helper ([camera.md](camera.md)); the analysis assumes the K1 Max mounting |
| `soak_fallback_gcode` | none | G-code `LIDAR_SOAK` runs when the LiDAR can't soak, e.g. your own probe soak (not the macro that calls `LIDAR_SOAK`) |
| `notify_macro` | `_NOTIFY` | your own macro for warnings, e.g. a phone notification: called as `<macro> MSG="..." LEVEL=info\|warn\|error` only when it exists; empty = never. In the message `"` becomes `'`, `;` becomes `,`, `\` becomes `/`, and `#` and `*` are dropped (G-code comment characters) |

## Status (`printer.lidar`)

| Field | What |
|---|---|
| `last_result` | the last result of `LIDAR_BED_MESH`, `MESH_COMPARE`, `SKEW_SCAN`, `SKEW_CALIBRATE`, `LIDAR_PA_ANALYZE`, `LIDAR_OFFSET_CALIBRATE`, `LIDAR_SCAN` (`name`, `x`, `y0`, `y1`, `scan_z`, `rows`, `secs`, `z`: the line-centre height, the median over the rows as -distance in mm, None when nothing was seen; `module_temp`) |
| `module_temp` | the module temperature (°C) of the last reading (`LIDAR_PREFLIGHT`, `LIDAR_SCAN`, each `LIDAR_SOAK` check, and before and after the commands that log it in `lidar_runs.jsonl`); None when that reading failed or before the first |
| `first_layer_armed` | a first-layer check waits for layer 2 |
| `preflight_ok` | `LIDAR_PREFLIGHT` in the last 3 h: True / False; None: not run (blocks nothing) |
| `preflight_reason` | why it failed, else empty |
| `soak_failed` | `LIDAR_SOAK`: True when the LiDAR could not soak, False when it did; None until it runs |
| `plate_clear` | `LIDAR_PLATE_CHECK`'s last verdict: True clear, False debris; None until it runs or when it was skipped |

## Saved variables (`variables.cfg`)

| Variable | Written by |
|---|---|
| `lidar_driver` | `LIDAR_DRIVER` |
| `lidar_timing` | `LIDAR_TIMING` |
| `lidar_x_offset`, `lidar_y_offset`, `lidar_x_per_z`, `lidar_y_per_z` | `LIDAR_OFFSET_CALIBRATE` |
| `lidar_module` | the module the offsets were measured with (`serial/crc32` of its calibration): `LIDAR_OFFSET_CALIBRATE`, or the first `LIDAR_STATUS` / `LIDAR_PREFLIGHT` |
| `lidar_twist`, `lidar_ytwist`, `lidar_grid`, `lidar_cal_by_temp` (runs tagged with their plate), `lidar_zero_log` (data only) | `LIDAR_TWIST_CALIBRATE`, `LIDAR_GRID_CALIBRATE` |
| `lidar_plate` | `LIDAR_PLATE NAME=` |
| `filament_pa` | per filament: `LIDAR_PA_CALIBRATE`, `LIDAR_PA_FLOW_CALIBRATE`, `LIDAR_PA_SAVE` / `LIDAR_PA_ANALYZE APPLY=1`; set by `FILAMENT_APPLY` (0.5 and older: one `lidar_pa`, no longer read) |
| `lidar_flow` | `LIDAR_PA_FLOW_CALIBRATE FLOW_METHOD=IR\|LIDAR`, `LIDAR_FLOW_SAVE` (experimental), applied by `FILAMENT_APPLY` |
| `fl_line_ramp` | the first-layer check (fitted line ramp per filament) |
| `last_filament_name` | `FILAMENT_APPLY` (default filament of the LiDAR calibrations; the full key `<name>\|<nozzle>`) |
| `nozzle_diameter` | you (`SAVE_VARIABLE VARIABLE=nozzle_diameter VALUE=0.6`): the nozzle when `FILAMENT_APPLY` gets no `NOZZLE=` (else 0.4); read, never written |
| `filament_alias` | `FILAMENT_ALIAS` |
| `sw_first_layer_check`, `sw_first_layer_learn`, `sw_first_layer_action`, `sw_lidar_mesh`, `sw_plate_check`, `sw_lidar_soak`, `sw_purge_check` | the switches (`_LIDAR_SWITCHES`; read directly without output pins) |
| `lidar_stream_mode` | `LIDAR_STREAM_MODE` |
| `sw_lidar_camera` | the `LiDAR_Camera` switch |
| `fl_zoffset` | the first-layer check with `First_Layer_Learn` on |
| `fl_bias` | `FIRST_LAYER_BIAS` |
| `lidar_plate_refl` | `LIDAR_PLATE_CHECK`: the laser exposure each plate needs (learned from clear checks) |

Every run of `LIDAR_BED_MESH`, `LIDAR_TWIST_CALIBRATE`, `LIDAR_GRID_CALIBRATE`,
`LIDAR_TIMING`, `LIDAR_OFFSET_CALIBRATE`, `MESH_BENCHMARK` and
`SKEW_CALIBRATE` also prints the module temperature before and after and
appends a line to `lidar_runs.jsonl` next to `klippy.log` (warm-up drift
data; the module doesn't compensate for its temperature).
