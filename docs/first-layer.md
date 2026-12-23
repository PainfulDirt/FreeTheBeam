# First-layer check

The LiDAR measures the real thickness of the first layer of every print:
it scans the bare plate under the objects before the print, the same rows
again after layer 1, and the difference is the plastic. Test print on the
development printer: 0.194 mm measured for 0.200 mm sliced.

## How a check runs

1. **Before** (`FIRST_LAYER_SCAN PHASE=before`, from `_LIDAR_PRINT_SCAN` in
   START_PRINT, after the mesh and the nozzle touch, before the purge): the
   bare plate under the file's objects (from `exclude_object`) + an 8 mm
   margin, in strips 26 mm apart and rows 2 mm apart. Rows get coarser until
   one scan fits `MAX_TIME` (120 s). Bed mesh is off during the scan.
2. **After** (`PHASE=after`, from the slicer's layer-change G-code at layer 2,
   or `FINAL=1` from END_PRINT for one-layer prints): the print pauses,
   retracts, lets the nozzle cool by 30 °C (no ooze on the part), scans the
   same strips and rows, heats up, refills the oozed tip (`TIP=`, default 5
   mm), lays a purge line (`PRIME=`, default 20 mm; like the start purge,
   `_KAMP_Settings` height and flow if present) in front of the objects, or
   beside or behind them when the front has no room, and resumes
   (`_FIRST_LAYER_AFTER`'s `prime_tip` / `prime_purge`; 0 and 0 = no prime).
   If the helper or the driver fails, the print goes on without the check.
   The after-scan never drives the nozzle down into the print: `FINAL=1`
   only scans after a one-layer print (print_stats' layer count, else the
   toolhead height), and a scan height below the nozzle skips the check.
   When the slicer passes the whole first layer (`PRINT_MIN` / `PRINT_MAX`,
   brim and skirt included), the prime line keeps off it too.
3. **Analysis** on the helper (`fl_analyze`): the thickness map (2 mm cells),
   median, p05-p95, tilt in X and Y, the plate drift between the two scans
   from the bare parts, and a value and a verdict per object. Reported in
   the console, and as an HTML page on the helper (`firstlayer/fl-<id>.html`,
   history in `firstlayer/history.jsonl`).

Example console output:

```
First-layer check: 0.194mm measured for 0.200mm sliced (-0.006), p05-p95 0.171-0.214 over 8100 mm2; tilt X -3 Y -4 um/100mm; plate drift between the scans +2 um
  Z offset now +0.000; for 0.200mm it would be +0.006 (measurement clean)
```

A 100 mm part adds about 3 minutes to the print.

## Verdict per object

Each object gets a verdict when the measurement is clean (at least 100
printed cells, p05-p95 within 0.15 mm, bare-plate fit within 30 µm rms)
and its outline holds at least 100 scanned cells:

- **failed**: no plastic in the whole outline, i.e. fewer than
  max(10, min(2 % of its cells, half its scan rows)) cells above the
  plate. A cell counts as plastic above max(0.3 × the layer + the LiDAR
  bias, min(3 × the bare plate's rms, 0.5 × the layer + bias),
  0.15 × the layer). Holes, recesses and thin walls leave an outline
  mostly empty without failing it: a single wall still puts a cell in
  every row it crosses.
- **borderline**: coverage under 80 % or median under 0.7 × the layer
  (after the bias): reported only.
- **ok**.

When no object has any plastic and the bare-plate fit is good, the check
says "nothing stuck" (those objects failed) even though there are too few
cells for a clean measurement.

**Raised** (a report, nothing acts on it, also when the measurement isn't
clean): an object with at least 8 cells (~8 mm²) more than
max(0.4 mm, 2 × the layer) above the plate (after the bias), anywhere in
its outline: a blob, a curled corner or plastic dragged by the nozzle.
Creality's own check (the 1.3.5.19 firmware) pauses the print on the same
kind of finding (≥ 60 points of a scan row ≥ 0.4 mm off the bare plate,
see [protocol.md](protocol.md#crealitys-first-layer-check)); on clean
0.2 mm prints on the development printer the map tops out at
0.34-0.40 mm in single cells.

```
  raised: PART_2, 14 cells above 0.40mm (highest 0.85mm): a blob, a curled corner or plastic on the nozzle? (report only)
```

```
  verdicts - failed: PART_3; ok: PART_1, PART_2
```

With the **`First_Layer_Action`** switch on (off in `lidar.example.cfg`),
the plugin acts on them right after the check:

- failed objects are excluded (`EXCLUDE_OBJECT NAME=`), one console line
  each;
- when every remaining object failed, or nothing stuck, the print pauses
  instead (nothing excluded): look at the plate, then `RESUME` or
  `CANCEL_PRINT`;
- at the end of a one-layer print (`FINAL=1`), or with the switch off, it
  only reports.

A thin light-coloured part on a dark plate can be missed by the LiDAR
(it reads translucent plastic low): print a thin-wall test with your plate
and filament before you switch the action on. On the development printer
a 0.8 mm single-line wall and a 2.5 mm frame in PLA Matte on textured PEI
came out "borderline", nothing excluded.

## Learning the Z offset

With the `First_Layer_Learn` switch on, each clean check moves the
filament's Z offset by half its error (at most 0.03 mm per print and 0.15 mm
in total). The offsets are stored per filament name and nozzle in `fl_zoffset`
(`variables.cfg`) and applied by `FILAMENT_APPLY` (`filament_store.py`)
after the nozzle touch at the next start. A check counts as clean with at
least 100 cells, a p05-p95 spread of ≤ 0.15 mm, an error of ≤ 0.15 mm and a
bare-plate drift of ≤ 30 µm rms. Failed and excluded objects are left out:
the error is then the cell-weighted median of the others.

## Learned correction map per plate

Each check also keeps where the layer came out thicker or thinner than its
median, per 10 mm cell and per plate, on the helper
(`firstlayer/corrmap.json`; a running mean over the prints, the newest
weighted 0.3). The plate is START_PRINT's `PLATE=` (passed to
`LIDAR_PREFLIGHT`), else `LIDAR_PLATE`'s, else `unknown`. With
`First_Layer_Learn` on, every LiDAR mesh of a print (not `MESH_BENCHMARK`'s)
has that plate's map taken off before it is made 0 at the zero reference:
only cells seen in at least 3 prints, the map's mean removed (the Z offset
handles the layer as a whole), each cell at most ±0.05 mm, bilinear between
the cell centres. A thicker cell lowers the mesh there. The console says
"First-layer correction map: N cells, plate P"; any failure leaves the mesh
as measured. When the print's mesh had the map taken off, the next check
folds what it measures plus the map as applied, so the map converges to
the whole error (not half of it). A map of 0.6.0 (one map, no plates)
becomes the plate `unknown`.

## LiDAR bias per plate/filament

The LiDAR doesn't read every filament on every plate at its true height:
white PLA on black smooth PEI read ~37 µm low against a contact probe on 9
pads (the check said 0.166 mm for a fine 0.200 mm layer), probably because
the laser shines into the translucent plastic. Such a bias would also be
learned into the Z offset. To measure it, print a few one-layer pads, probe
each pad and the bare plate beside it (pad minus plate = true height) and
compare with a `LIDAR_SCAN` (or the check's own reading) of the same pads.
Then save LiDAR minus true height for the current plate (`LIDAR_PLATE`) and
filament, e.g. `FIRST_LAYER_BIAS VALUE=-0.037`; the check takes it off
before it reports or learns and says so in the console ("LiDAR bias ...
taken off"). `FIRST_LAYER_BIAS` alone lists the values, `CLEAR=1` removes
one.

## Purge patch check

`LIDAR_PURGE_CHECK` (switch `Purge_Check`, hook `_LIDAR_PURGE`, off by
default) measures the first layer before the print starts: the purge is a
20x12 mm patch beside the print, scanned before and after it is printed, the
same way as the first-layer check. It reports how far the Z offset is off.
From START_PRINT it only reports: `FILAMENT_APPLY` has already set the Z
offset, and a second correction would stack on it. Without room for the
patch your own purge runs (`variable_line_purge`). See
[commands.md](commands.md).

## Setup

1. Helper service running and `service:` set in `[lidar]`.
2. `klipper/filament_store.py` linked next to `lidar.py`, and from
   `klipper/lidar.example.cfg`: `[filament_store]`, the switches
   `First_Layer_Check` / `First_Layer_Learn` / `First_Layer_Action` and the
   hooks `_LIDAR_PRINT_START`, `_LIDAR_PREFLIGHT` (optional: the check
   is skipped after a failed pre-flight), `FILAMENT_APPLY`, `_LIDAR_PRINT_SCAN`,
   `_FIRST_LAYER_AFTER`, `_LIDAR_PRINT_END`, `_LIDAR_PRINT_CANCEL`. Where
   each one goes is in the comments there and in
   [install-k1max.md](install-k1max.md).
3. Slicer:
   - object labels on (`exclude_object`),
   - START_PRINT gets the first-layer height and the filament
     (OrcaSlicer: `FIRST_LAYER_HEIGHT=[initial_layer_print_height]
     FILAMENT_TYPE={filament_type[initial_extruder]}
     FILAMENT_NAME="{filament_settings_id[initial_extruder]}"
     NOZZLE=[nozzle_diameter]`; values are kept per nozzle), and for a
     prime that keeps off brim and skirt the whole first layer
     (`PRINT_MIN={first_layer_print_min[0]},{first_layer_print_min[1]}
     PRINT_MAX={first_layer_print_max[0]},{first_layer_print_max[1]}`),
   - layer-change G-code: `{if layer_num == 1}_FIRST_LAYER_AFTER{endif}`
     (on its own line).

## Limitations

- Thin lines (parts under ~40 mm) read slightly low on PLA: the laser sheet
  has a thickness and a narrow line ramps the profile. Widths and areas are
  reliable, single peaks are not.
- The scan needs the objects inside the LiDAR's reach (see
  [bed-mesh.md](bed-mesh.md)); outside it the check is skipped and the print
  runs normally.
