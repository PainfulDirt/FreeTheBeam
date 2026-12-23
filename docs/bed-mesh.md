# LiDAR bed mesh

`LIDAR_BED_MESH` builds a normal Klipper bed mesh profile from LiDAR
readings instead of probe touches. On the development printer it matches the
Microprobe's accuracy and is 5-10x faster, so it is that printer's
START_PRINT mesh since 2026-11-01. It needs the helper service.

## Levels

| Level | Name | How | Points | Time (full bed, K1 Max) |
|---|---|---|---|---|
| 1 | quick | frames along columns, moving 150 mm/s | 7x7 | ~20 s |
| 2 | fast | moving 120 mm/s | 12x12 | ~40 s |
| 3 | normal | moving 60 mm/s | 20x20 | ~1.8 min |
| 4 | fine | strips side by side, the whole 28 mm laser line | 30x30 | ~4.9 min |
| 5 | ultimate | level 4 + a 5x5 grid of nozzle touches, fitted to them | 30x30 | ~13.5 min |

Moving frames are kept only while the toolhead is at full speed (or
standing), and each is placed with Klipper's trapq over its exposure window.
`MOTION=dwell` stands at every point instead (levels 1-3). `ADAPTIVE=1`
meshes the printed objects only (+5 mm), always including the
`zero_reference_position`: the LiDAR measures distance, not absolute height,
so the mesh is made 0 where Z was homed or touched.

The LiDAR can only look where the nozzle can take it: the area is the travel
shifted by the laser offset, narrowed by `mesh_min`/`mesh_max`
(`LIDAR_SETUP_CHECK` prints it). On a K1 Max: X 5-270 x Y 5-265 (to X 284
with levels 4-5); the laser looks 36 mm left of and 21 mm in front of the
nozzle, so the right ~30 mm and the back ~35 mm are out of view. With `FALLBACK=1` (the START_PRINT hook
uses it) anything the LiDAR can't do (objects out of reach, service down, a
failed scan) falls back to `BED_MESH_CALIBRATE` and the print goes on.

With `First_Layer_Learn` on, a LiDAR mesh has the first-layer checks'
learned correction map of the plate taken off (at most ±0.05 mm a cell;
[first-layer.md](first-layer.md#learned-correction-map-per-plate)).

Every mesh is also kept on the helper (`meshes/`, `heightmap-*.json`).

## Calibration

The LiDAR sits in front of the nozzle, so anything that tips the toolhead
reads as height. Two corrections are measured against touches (the nozzle
itself with load cells, or your touch method) and applied to every LiDAR
mesh:

- **X-beam twist** (`lidar_twist`): the gantry tips the toolhead forwards or
  backwards by an amount that changes along X. On the development printer:
  about +0.1 to -0.1 mm across the bed.
- **Error along Y** (`lidar_ytwist`): a curve rising ~50 µm front to back on a
  70 °C bed. The cause is not known; the correction is measured, not modelled.

`LIDAR_MESH_CALIBRATION` (macro, ~16 min) measures both with
`LIDAR_TWIST_CALIBRATE AXIS=X` and `AXIS=Y`. `GRID=7,5` measures a whole grid
instead (~25 min): at every point the nozzle taps until 3 readings agree,
then the LiDAR looks at the same spot; the differences split into an X curve,
a Y curve and a remainder (reported, with suspect points). The method follows
[Axis Twist Mesh](https://github.com/sterling5241/axis-mesh) by sterling5241,
used with the author's permission.

Both calibrations interleave passes in alternating direction and fit one
linear drift, because the toolhead warms up during the run (~6 µm/min seen).
The bed heater is switched off only for each touch, so the bed stays at print
temperature.

Every run is stored with its bed temperature in `lidar_cal_by_temp`; meshes
use the mean of all runs on a hot (≥ 45 °C) or cold bed. Grids at 60, 70 and
100 °C agreed within the run-to-run scatter (10-14 µm), so more runs give
better tables. Runs are tagged with the plate on the bed (`LIDAR_PLATE
NAME=smooth_pei`, since 0.5.0) and meshes use only the current plate's runs
(untagged older runs where the plate has none, other plates' never): set the
plate before calibrating a new one; `LIDAR_PLATE` alone lists the plates and
their runs. `RESET=1` forgets the current plate's runs and the untagged ones
(all of them when no plate is set): do that after changing the LiDAR mount or
the gantry.

A moving column (levels 1-3) that got too few frames, e.g. after a lost
frame on USB or Wi-Fi, is scanned again (at most 2 columns, fewer than 30 %
of the median column's frames) before the mesh is made.

## Measured accuracy

One K1 Max, glass bed + textured PEI, 2026-10-29 to 2026-11-01.

**Against 36 nozzle touches** (`MESH_BENCHMARK`, bed 70 °C, grid tables):

| Method | rms vs nozzle | Time |
|---|---|---|
| LiDAR level 1 | 18.5 µm | 21 s |
| LiDAR level 2 | 18.3 µm | 35 s |
| LiDAR level 3 | 18.4 µm | 95 s |
| Microprobe 12x12 | 18.9 µm | 764 s |

Level 2 repeated: 8.3 µm rms between two meshes.

**Printed** (9 pads 30x30 mm at X/Y 60, 150, 240, PLA, bed 70 °C, first-layer
thickness measured by the first-layer check, same file, only the mesh
changed):

| Mesh | Mesh time | Pads, rms around their mean |
|---|---|---|
| LiDAR level 3, fresh tables | 80 s | 16.8 µm |
| Microprobe, fresh twist table | ~13 min | 17.7 µm |
| LiDAR level 3, 3-day-old X table | 80 s | 21.7 µm |

Stale tables show up (an 18 µm X shape with the old table): rerun the
calibration after hardware changes.

## Comparing and benchmarking

- `MESH_COMPARE A=lidar B=default` reports offset, plane, rms and the worst
  points between two profiles, and what made each of them.
- `MESH_BENCHMARK_RUN` (macro) heats and soaks the bed, then runs
  `MESH_BENCHMARK`: every method on one area, judged by a grid of nozzle
  touches, with a JSON + HTML report on the helper (`benchmarks/`).

## Bed soak

A heated bed keeps moving after it reaches its temperature. On the
development K1 Max's glass plate the corners moved against the centre for
several minutes. `LIDAR_SOAK` (switch `LiDAR_Soak`, hook `_LIDAR_SOAK`, off
by default) waits until the Z home spot and the four mesh-area corners stop
moving against each other: a check every 40 s, done after two checks in a
row under 0.012 mm (at most 18 checks). A drift that moves all spots alike,
such as the LiDAR warming up, cancels out. Home Z after it. When the LiDAR
can't soak, `soak_fallback_gcode` in `[lidar]` runs your own soak instead.
See [commands.md](commands.md).

## Limitations

- Needs the helper service; the printer alone is too slow for it.
- Needs a touch method (`touch:` in `[lidar]`) for the calibrations and
  level 5. Load cells touch with the nozzle itself; a probe works but is
  less accurate (it has its own twist). Without one, levels 1-4 still run,
  but without twist/Y correction.
- Not absolute: Z=0 comes from homing / your nozzle touch.
- Textured PEI scatters ±13-20 µm per spot between what the nozzle touches
  and what the laser sees. That is why only smooth curves are fitted, never
  per-spot tables.
