# What has been tested

Everything in this release runs on the development printer: a **Creality K1
Max** with Simple AF (Pellcorp) + Kalico (`nov2026` build since 2026-12-06,
`aug2026` before), Microprobe V2, load cells, glass bed
+ textured PEI (black smooth PEI for the camera work, since ~2026-11-03),
LiDAR firmware 1.0.13 (the camera work: the developer's own patched module
firmware, see below), helper service on a Raspberry Pi 4 (1 GB). Dates are when a feature was verified; "in use" means it has run in
normal prints since then.

## Driver and scanning

| Feature | Tested | Result |
|---|---|---|
| Open driver `lidar-direct.py` | 2026-10-12, in use; the only driver since 2026-11-01 | Same points as Creality's middleware, same scans; 5-min soak with 0 errors; ~5 % CPU, 12.5 MB; ~15 % more frames/s |
| Authentication and init without vendor software | 2026-10-12, at every boot since | |
| Frame streaming + `LIDAR_TIMING` | 2026-10-12 | Frame period 199 ms; frame window measured per driver |
| Dwell scans locked to the frames (`LIDAR_SCAN`) | 2026-10-12 | 51 rows in 12-14 s (was 20-21 s); 0 rows missed in 3 runs; matches a stop-mode scan within the scan noise |
| Helper service + bridge | 2026-10-07, in use | Meshes, first-layer checks and analysis run on the Pi |
| Boot script `lidar-start.sh` | in use; `restart` (from `LIDAR_DRIVER`) 2026-11-17 | `LIDAR_DRIVER` gives the driver a new PID; after `laser_power.sh restart` the driver re-initialises on EIO and keeps running |
| Helper down mid-print (0.5.0: non-blocking connect, 30 s "down" memory) | 2026-11-17, Pi cut off with the bed at 60 C | 10 s reply timeout, 3.1 s connect, then instant failures; no Klipper timer errors; recovers when the Pi is back |
| Service on the printer itself (local mode, `service_local`) | offline tests only (0.5.0) | not yet run on the K1 |
| Stream mode 1 (`LIDAR_STREAM_MODE`) | 2026-11-02 | 10.7 instead of 5 frames/s; dwell strip 11 vs 13 s (moves dominate), meshes ~12 µm rms noisier: left at 0 |
| `LIDAR_STATUS` firmware/serial/temperature, `SELFTEST=1`, `AMBIENT=1` | 2026-11-02 | ~615 points per frame with the laser off in room light |
| Camera webcam (`--camera-port`, `LiDAR_Camera` switch) | 2026-11-02, in use | ~1.5 pictures/s at 512x288 on the developer's patched module firmware 1.0.18 (stock 1.0.13: 800x300, ~1/s, not measured as carefully) |
| `ir_photo` (1600x1200 JPEG through the driver) | 2026-11-08 | 3.3 s (fill light) / 2.4 s (laser); exposure and stream restored |
| Exposure per job (`auto_exposure`) | 2026-11-08 | Black smooth PEI: 1000 -> 887 points, 4000 -> 1472 (full line); bare-plate height the same within 2 µm at 1000-8000 |
| Median per bin in scan rows | deployed 2026-11-08 | offline test; no separate before/after comparison |

## Calibrations

| Feature | Tested | Result |
|---|---|---|
| `LIDAR_OFFSET_CALIBRATION` (LiDAR, 2-layer cross) | 2026-10-06 | Laser line at nozzle X -36 / Y -21.2 (Creality's stock value: -23.2 in Y) |
| `LIDAR_OFFSET_CALIBRATION` with the camera (1-layer cross) | 2026-11-08 | The camera found the cross at both heights and put the X offset 0.53 mm from the old LiDAR value; the LiDAR's point cloud of a printed line confirmed ~0.5 mm (camera mapping and LiDAR within 0.09 mm). The LiDAR's own fit of the thin white cross failed, hence the camera-only rule (within 1 mm of the current offsets); the saving rules are tested offline |
| `LIDAR_PA_CALIBRATION` (LiDAR) | by 2026-10-07 | PA 0.0431 for a PETG; on thin white PLA on black PEI the LiDAR reads the lines low and PA scattered (0.0475 / 0.0302) |
| `LIDAR_PA_FLOW_CALIBRATION` (camera), PA | 2026-11-08, white matte PLA on black smooth PEI | **PA 0.0361** (r² 0.90), saved and in use |
| `LIDAR_PA_FLOW_CALIBRATION` (camera), flow (0.4.0 width method) | 2026-11-08 | 0.921 -> M221 S108.6, but a printed A/B check (pads at 100 / 104.3 / 108.6 %) looked best at 104 %: **~4 % low**; replaced by the flow bands in 0.5.0 |
| Flow bands, camera rule (0.5.0) | offline, on band photos of 2026-11-08 | picks 104 % at exposure 1000 (the band judged best by eye); at exposure 2000 the rule is on its edge and picks 108 % |
| PA/flow benchmark (`BOTH`, 0.5.0) | 2026-11-12, one print | camera PA 0.0376 (not saved: the user kept 0.0361); the flow bands gave no result in that run. LiDAR band rule still provisional |
| `SKEW_SCAN` / `SKEW_CALIBRATE` | 2026-10-30, in use | -0.20° (-0.35 mm per 100 mm), saved as skew profile `lidar` |
| `LIDAR_TWIST_CALIBRATE AXIS=X/Y` | 2026-11-01 | Y error +22 ± 4 µm/100 mm (cold bed), confirmed by A/B prints |
| `LIDAR_GRID_CALIBRATE` (`LIDAR_MESH_CALIBRATION GRID=7,5`) | 2026-11-01, at 60, 70 and 100 °C | Rest after the X and Y curves 11-13 µm rms; the three temperatures agree within run-to-run scatter |
| `LIDAR_MESH_CALIBRATION` with the bed heater restored after a failed touch (0.5.0) | 2026-11-17, at 60 °C | ran through; X line to X269 |
| `LIDAR_PLATE` (calibration runs per plate, 0.5.0) | 2026-11-17 | the K1's runs tagged by date (textured / black PEI); meshes use the current plate's runs |
| `LIDAR_XY_CHECK` | 2026-12-31, on the photos of that day's experiment on the K1 Max (textured PEI) | a diagonal row of 113 photos gives one spot of 0.09 mm at X+Y 289; the rows along X and Y and a check row at Y100 of the same day have it in the same place |
| `LIDAR_XY_CHECK_RUN` on the printer | 2027-01-01, K1 Max (textured PEI), both motors (22 min) and motor A once more (11 min) | no bad spot, ripple within 0.035 mm; the spot of the day before is gone; the two runs of motor A differ by 5.5 µm rms. Cartesian printers: offline tests only |
| `CREALITY_PA_TEST` | prints | Read by eye; not scanned or analysed |

## Bed mesh

| Feature | Tested | Result |
|---|---|---|
| `LIDAR_BED_MESH` levels 1-5 | 2026-10-29 to 2026-11-01 | Agree with the Microprobe within 16-18 µm rms |
| `MESH_BENCHMARK` (36 nozzle touches as truth, bed 70 °C) | 2026-11-01 | LiDAR L1/L2/L3 18.5/18.3/18.4 µm in 21/35/95 s; Microprobe 18.9 µm in 764 s; L2 repeat 8.3 µm |
| LiDAR mesh in START_PRINT (`LiDAR_Mesh`, adaptive, probe fallback) | 2026-11-01, in use | 9-pad prints: 16.8 µm rms (LiDAR, 80 s) vs 17.7 µm (Microprobe, ~13 min); 16.2 µm with averaged grid tables (2026-11-02) |
| Skew-aware reach checks | 2026-11-01 | All levels 1-5 and dwell pass with the skew profile loaded |
| `MESH_COMPARE` | in use | |
| Adaptive mesh of a thin/small object area (0.5.0: at least 20 mm a side, this axis only) | 2026-11-17 | X50-250 Y140-150 -> mesh X50-250 Y135-155 (0.4.0 collapsed it to 20 mm) |
| Rescan of a column with too few frames (0.5.0) | offline tests; the trigger (one lost first column after a frame timeout) seen 2026-11-17 | |

## First layer

| Feature | Tested | Result |
|---|---|---|
| `FIRST_LAYER_SCAN` (`First_Layer_Check`) | 2026-10-29, in use | 0.194 mm measured for 0.200 mm sliced; per-pad values in 4 A/B prints |
| Prime line after the scan pause | 2026-11-01 | Layer 2 starts clean |
| Tip refill + purge line placed in front of / beside / behind the objects (0.5.0, `TIP=`, `PRIME=`) | 2026-11-17, a 9-pad print with the check (pause 378 s) | print completed; FL 0.166 mm for 0.200 (-34 µm, 59 µm curved drift taken off) |
| Check skipped (not aborted) when the helper or the driver fails (0.5.0) | offline tests | |
| Curved plate drift between the scans (0.3.1) | 2026-11-02, two 9-pad prints re-analysed | The bare plate between the pads showed a 40-60 um bowl; taken off as a quadratic surface the pads spread 6.1 / 7.5 um rms instead of 16.2 / 23.3, median 0.204 mm for 0.200 (a contact probe on the pads agreed); a strip-shift print ruled out the laser line itself |
| `First_Layer_Learn` (Z offset per filament) | in use since 2026-10-31 | |
| Verdict per object, `First_Layer_Action` (0.6.0) | 2026-12-14, one print (3 pads, a 2.5 mm frame, 0.8 mm single-line walls; PLA Matte on textured PEI) | pads 0.205-0.208 mm for 0.200; frame and thin walls "borderline", nothing excluded or paused. Not tested: thin light parts on a dark plate, a real failed object |
| Prime outside brim/skirt (`PRINT_MIN` / `PRINT_MAX`, 0.6.0) | offline tests | not yet seen in a print |
| After-scan gate (no `FINAL=1` scan on a finished part, no scan below the nozzle; 0.6.0) | offline tests | |
| Filament card (`filament_store.py`: aliases, " vN" fallback, PA per filament; 0.6.0) | 2026-12-14, runs at every print start on the development printer | the PA path not yet seen with a saved PA |

## Kalico versions

The K1 Max moved from Simple AF's Kalico `aug2026` (v2026.08.00-35) to
`nov2026` (v2026.10.00-248-ge907be1b, new MCU firmware) on 2026-12-06. The
0.5.2 changes ran there in the development printer's copy of the plugin
(same three API fallbacks); FreeTheBeam's own `lidar.py` is covered by
offline tests of both API shapes.

| Feature | Tested | Result |
|---|---|---|
| Plugin start, `MESH_COMPARE` (twist compensation read from the per-probe mesh) | 2026-12-06 | clean start; twist reported ON |
| `LIDAR_BED_MESH` level 1 | 2026-12-06 | 26 s, same as on `aug2026` |
| `LIDAR_TIMING APPLY=0` | 2026-12-06 | within ~3 ms of the values saved on `aug2026` (not re-saved) |
| `LIDAR_MESH_CALIBRATION` at 60 °C (load cell touches via `PROBE PROBE=load_cell_probe`) | 2026-12-06 | ran through and saved; X -69 ± 8, Y +7.3 ± 3.3 µm/100 mm |
| LiDAR mesh in START_PRINT | 2026-12-06, one print | level 2 adaptive, 8x5 points in 18 s; print completed, no Klipper timer errors |

## 0.7.0

The print checks below ran in the development printer's copy of the plugin
(the code FreeTheBeam 0.7.0 was ported from); the 2026-12-23 additions were
deployed there the same way and checked on the K1 Max without moving it.

| Feature | Tested | Result |
|---|---|---|
| `LIDAR_PREFLIGHT` in START_PRINT | 2026-12-21/22, two prints | OK (module 34.2 / 43.6 °C, coverage 0.97 / 1.00) |
| `LIDAR_SOAK` in START_PRINT | 2026-12-22, one print | settled after 3 checks in 113 s (largest change 0.006 mm, module 44 °C) |
| `LIDAR_PLATE_CHECK`, `LIDAR_PURGE_CHECK`, `LIDAR_LAYER_CHECK`, `LIDAR_TREND`, learned map per plate | offline tests | not yet seen in a print |
| Driver: module status, laser and fill-light state (0x55 `01`), `over_temp_c` | 2026-12-23 | `LIDAR_STATUS` shows them; the laser state follows `open_flow` / `close_flow` (module GPIO) |
| Driver: `t0` in point-cloud replies | 2026-12-23 | present and before `t` (bed out of range: empty frames, 0.2 ms apart) |
| Module watch (`lidar_module`) | 2026-12-23 | saved at the first `LIDAR_STATUS`; another module or a recalibration tested offline |
| Over-temperature warning | offline tests | the module stayed at 43 °C |
| `LIDAR_TIMING` from `t0` | 2026-12-23, K1 Max, homed, clear plate | level 0: frame every 198.8 ms, window 130..84 ms before the reply starts (from `t`: 189..143 ms before it arrives; the ~60 ms between them is the frame's transfer), level 1: 170.3 ms, 130..74 ms; twice within 2 ms; saved with `"t0"` |
| Dwell scan and mesh with the `t0` timing | 2026-12-23, K1 Max | `LIDAR_SCAN MODE=dwell` 40 mm: 101 rows in 25 s, none filled in from neighbours; `LIDAR_BED_MESH LEVEL=1`: 83 frames, 14 dropped (as before), range 0.196 mm |
| Pre-flight at scan height after a move to the back right, with the skew correction | 2026-12-23, K1 Max | 0.7.0 skipped it (the start position skewed twice); fixed after 0.7.0: coverage 0.99 |
| Raised plastic in the first-layer check | offline tests + 4 real first-layer maps | 0 / 0 / 0 / 1 cells above 0.4 mm on clean 0.2 mm prints (8 needed) |

## 1.0.0: the installer

The installer (`sh install.sh`) was not run for real on the development
printer: it would have replaced that printer's own copy of the plugin and
its setup. What ran instead:

| Feature | Tested | Result |
|---|---|---|
| Installer tests (fake roots for a K1 and a Klipper host, a fake Moonraker) | 2026-12-23, Python 3.8.20 and 3.12 | 260 tests pass; the other suites pass on Python 3.8 too |
| `install.sh`, `get.sh`, `k1max/lidar-start.sh` | 2026-12-23 | parse in BusyBox `sh` (the K1's) and dash |
| `install --dry-run` on the K1 Max (a manual install, mid-print) | 2026-12-23 | refused without `--replace` (the manual `[lidar]`); with it nothing changed, the driver and Klipper restarts left for after the print |
| `check` on the K1 Max | 2026-12-23 | lists the manual install's links, exit 1 |
| `helper 192.168.1.28 --dry-run` on the Raspberry Pi | 2026-12-23 | nothing changed; `install` there (no Klipper) refused with a message |
| A real install on a Klipper host: Debian 12 with systemd, mainline Klipper (Linux MCU) and Moonraker, in a container, no display, no LiDAR attached | 2026-12-23 | plugin links, udev rule, `lidar-direct`, `lidar-helper` and `freethebeam` units enabled and running, Moonraker restarted with no warnings and the update manager entry, Klipper ready; `LIDAR_STATUS` and `LIDAR_SETUP_CHECK` answer (driver and service ok); the webcam added and removed; `upgrade` kept an edited `lidar.cfg` (new version as `lidar.cfg.new`); `uninstall` left the files as before the install, apart from the moved `freethebeam/` and Klipper's empty `variables.cfg` |

## Not tested

- Any other printer, LiDAR firmware or firmware stack. Since 0.3.0 the code
  supports other Klipper printers ([install-other-printer.md](install-other-printer.md)),
  and the K1 Max still behaves the same (offline regression tests), but no
  other machine has run it yet. The `probe` and `gcode` touch methods and the
  `host/` install are tested offline only.
- Running without the helper service beyond basic scans.
- The connector pinout ([pinout.md](pinout.md)).
- 2.5 Mbaud on the serial link (needs a setting stored in the module's flash).
- The camera calibrations on any other plate/filament than white matte PLA
  on black smooth PEI, on stock module firmware 1.0.13 (the 2026-11-08 runs
  were on the developer's patched 1.0.18 build; the 1600x1200 pictures the
  calibrations use are the same capture command), or with any module mount
  other than the K1 Max's.
- The camera webcam on mainline Klipper (`--camera-switch none`) and
  `--webcam` with Mainsail.
