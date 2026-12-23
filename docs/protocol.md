# Protocol

Everything we know about talking to the Creality "AI LiDAR" module, from the
vendor's own binaries and firmware, recorded traffic, and a lot of testing on
one K1 Max. The driver in [`driver/`](../driver/) implements all of this.

> ## Do NOT send these
>
> The module stores some things in its own flash or hangs. Nobody has a
> recovery procedure.
>
> - **0x05 calibration (sticker)**: stores wrong geometry in the module if your
>   plate isn't at the stock height. Same for the middleware's
>   `set_laser_cali_step`.
> - **0x56 IR image capture with type 0** (middleware: `create_ir_image`
>   type 0): pushes the picture by YMODEM and waits forever for a receiver;
>   the module stops answering until power-cycled. Types 1 (raw) and 2
>   (JPEG) work; the driver only ever sends type 2 (`ir_photo`, the camera).
> - **0x1B UART config**: saved in the module's flash. Anything that expects
>   1.5 Mbaud can't talk to it afterwards.
> - **0x10, 0x19, 0x1A OTA firmware update**, **0x12 restore** and **0xAA** (sets the "authorised" flag unchecked, a debug backdoor).
> - **0x58 watchdog time** (written to flash) and **0xAB** (hangs on purpose).
> - Frames starting with **0xF5** (a second protocol without authorization
>   that can write the serial number and the calibration to flash): the
>   driver only builds 0xAF frames.
>
> `driver/lidar_serial.py` refuses all of these (`UNSAFE`) and
> `lidar-direct.py` answers code 103 to the matching socket commands.

## Socket API (served by lidar-direct.py and by Creality's cx_ai_middleware)

Unix socket `/tmp/ai_server_uds`. Request = JSON + `0x03` (ETX), reply the
same. Use **one persistent connection**: the middleware leaks a descriptor
per connection and stops accepting after a few thousand.

```
{"control": "set_laser_open"}                  -> {"result": {"code": 0}}
{"control": "open_flow"}                       start streaming
{"control": "set_point_cloud_level", "level": 0}   0 = all points, 1/2 = 1/2, 1/4
{"control": "get_point_cloud"}                 -> {"result": {"code": 0, "point_cloud": [[x,y,z], ...]}}
{"control": "close_flow"}, {"control": "set_laser_close"}
{"control": "get_laser_exposure"} / "set_laser_exposure" {"exposure": n}   default 1000
{"control": "get_laser_gain"} / "set_laser_gain" {"gain": n}               default 1000
```

Without `open_flow`, `get_point_cloud` returns code 4 and no points.

lidar-direct.py also answers (since 0.4.0):

```
{"control": "set_stream_mode", "mode": 0|1} / "get_stream_mode"   module stream mode (below)
{"control": "get_sensor_temp"}       -> {"temp": 46.1}            module temperature, C
{"control": "get_module_info"}       -> version, sn, temp, timings, stream_mode, level, cal
{"control": "get_timings"}           patched module firmware >= 1.0.16 only, else 103
{"control": "self_test"}             -> {"self_test": 0, "laser_ok": true, "light_ok": true}
{"control": "ambient_points"}        -> {"points": [n, n, n]}     points found with the laser off
{"control": "ir_photo", "res": 3, "exposure": 1000, "light": 1, "laser": 0}
                                     -> {"jpeg": base64, "w", "h", "exposure", "intr", "secs"}
```

`ir_photo` (the helper's camera calibrations) stops the stream, sets the
exposure, fill light and laser as asked, takes one JPEG (0x56 type 2 + 0x57)
and puts exposure, laser and stream back as they were, also when the capture
fails; `intr` are the camera's fx, fy, cx, cy from 0x1E. With `--camera-port
N` the driver also serves the camera over HTTP (`/` a page, `/snapshot` one
JPEG), only while the camera switch is on and the LiDAR has been idle for
10 s (docs/camera.md).

All commands (dispatch table in `.rodata`): `open_flow close_flow
get_point_cloud get_level_value set_point_cloud_level get_point_cloud_level
module_restart set_laser_open set_laser_close set_fill_light_open
set_fill_light_close create_ir_image get_an_ir_image get_flow_detection
get_select_line set_laser_cali_step set_laser_coor get_laser_coor
get_first_floor_detect get_laser_exposure set_laser_exposure get_laser_gain
set_laser_gain set_laser_point_cloud_mode set_laser_roi_area
set_take_over_model get_laser_offset get_laser_offset_0.2mm
get_flow_detection_new get_first_floor_detect_new`

Result codes seen: 0 ok, 4 no data, 101 LiDAR not ready, 102 the module
refused, 103 missing/invalid parameters.

In the 1.3.5.19 middleware only two algorithms are real:
`get_first_floor_detect_new` (below) and `get_laser_offset_0.2mm_new`, which
runs Creality's separate `lidarCalib` program (an ICP match of a scanned
test print, trimmed mean of the shifts). `get_flow_detection_new`,
`get_laser_auto_test_result`, `get_laser_offset`, `get_laser_offset_0.2mm`,
`get_laser_offset_two_point`, `get_select_line` and `get_level_value` are
stubs (they parse their arguments, then answer 102/103), and
`get_flow_detection` returns only the point cloud. lidar-direct.py doesn't
implement them.

### Creality's first-layer check

`get_first_floor_detect_new` (`scan1_path`, `scan2_path`, `gcode_path`) is
the one algorithm left in the 1.3.5.19 middleware (traced with Ghidra,
2026-12-23). master-server scans the first layer's bounding box twice, bare
plate before printing and the printed layer after, toolhead at Z offset +
10 mm, the Y axis sweeping at 20 mm/s in stripes 30 mm apart: level 2 and a
frame every 150 ms up to 10000 mm2 (rows every 3 mm), 200 ms up to 22500,
level 4 and 250 ms above. Per scan row the middleware fits a straight line
through the bare plate, takes each printed point's distance from it, and
calls the row:

- missing: nothing more than 0.055 mm above the plate where the G-code has
  a point within the row's X span +- 1 mm and Y +- 0.3 mm;
- raised: 60 points or more at least 0.4 mm off the line;
- ok otherwise.

The print pauses (result 1) when a raised row's mean is above 1.8 mm, two
rows are raised, raised rows are more than 10 % of the rows, or missing rows
more than 50 %. So it passes anything but a mostly empty plate, and it does
catch blobs and lifted plastic: FreeTheBeam's check reports the latter as
`raised` ([first-layer.md](first-layer.md)). The 1.3.2.1 firmware's Python
version (`First_Layer_Detect_New` in `ai_app_laser.so`) has the same
constants (0.055 mm, 0.05 / 0.4 mm, +-1 / +-0.3 mm, 1.8 mm, 10 / 50 / 50 %).

### Creality's LiDAR PA test (1.3.2.1)

`get_flow_detection_new` (a stub in 1.3.5.19, where PA comes from the
camera) ran `flow_detection_new_version_4node` in `ai_app_laser.so`
(Cython, traced 2026-12-23). It doesn't measure the lines: per scan row it
fits the bare plate's profile with a straight line, keeps printed points
more than 60 um above it, cuts them into four windows along the line (one
zig-zag each; 8 rows x 4 = 32 PA values, 0.020 + 0.008 per row + 0.002 per
zig-zag), scales each cloud to [0, 1] per axis and compares it, point by
point after stretching or cutting to the same count, with two point clouds
of a reference print stored in the binary: first the row closest to the
reference row, then in it the zig-zag closest to the reference zig-zag. The
PA of that zig-zag is the answer. Tied to fixed scan rows and line
positions; nothing in it is worth copying (`LIDAR_PA_CALIBRATE` measures
each line's bulge after slowing down and thinning after speeding up
instead).

### Creality's camera PA test (1.3.5.19)

In 1.3.5.19 the PA calibration uses the LiDAR's camera, not its point
cloud (master-server `AppFuncModule.c`, `/usr/bin/yolo_attention`; traced
2026-12-23). The test print is a zig-zag of diagonal 12.5 mm segments at
180 mm/s (acceleration 12000 mm/s²), the PA changing per segment: 20 values
0.020-0.096 in steps of 0.004, five per column (steps of 0.016) and four
columns offset by 0.004. master-server sets the exposure to 9000, switches
the fill light on and takes five 1600x1200 JPEGs over it
(`create_ir_image` type 2, resolution 3). Each goes through
`yolo_attention`, a YOLOv5n network on ncnn (`/usr/lib/yolov5/best_ll`)
whose boxes carry an extra score per segment. Boxes less than 150 px from
the left edge are dropped, and of two boxes less than 70 px apart the
weaker one. With `--result=1` on the fifth picture it takes the picture
with the highest mean score, fits a Gaussian of fixed width (sigma = 5
segments, a log-linear least-squares fit) to that picture's scores in order
along the line, and prints the peak as "End Position = <PA>". master-server
takes that number as the pressure advance, or fails if it is negative. So
the network judges what "good" looks like from training data; there is no
measured quantity to copy. `LIDAR_PA_CALIBRATE METHOD=IR` measures line
widths at the speed changes instead.

`create_ir_image` (`type` + `resolution`, both ints) + `get_an_ir_image`
(`file_path`, `file_size`): pictures from the LiDAR's camera through the
middleware. **Never type 0** (see the box at the top). Type 1 = raw 8-bit,
type 2 = JPEG; resolution 0 800x300, 1 800x600, 2 1600x600, 3 1600x1200.
Creality uses type 2 (flow detection: resolution 3, fill light on).

## Serial protocol (host <-> LiDAR module)

From the middleware (`LaserDrive.c`, `SerialPort.c`) and the module's own
firmware (RISC-V, FreeRTOS, `3D-CONTOUR-WQ-V1013-O.bin`), checked against
recorded traffic and used by the open driver (`lidar_serial.py`,
`lidar-direct.py`).

Port `/dev/serial/by-id/creality-laser`, **1 500 000 baud**, 8N1, raw.

```
AF FF | len (u16 LE, = 2 + payload) | src | cmd | payload | checksum (u16 LE)
checksum = -(sum of all bytes before it) & 0xffff
src 01 = host, 02 = module (replies echo cmd)
```

Replies: set commands and actions answer `status` (0 = ok); getters 0x03 0x07
0x09 0x0B 0x0D 0x0F 0x16 0x18 0x55 0x59 answer the bare value; the others
answer `status + data`. Simple commands take ~8 ms.

| cmd | name (firmware) | request payload | reply |
|---|---|---|---|
| 0x01 / 0x02 | stream on / off (also switch the laser on / off) | - | status: 0 ok, 1 IR sensor error (no stream), **2 = module >= 75 C: streams anyway** (a warning, the driver answers `over_temp`) |
| 0x03 | software version | - | 3 bytes (1.0.13) |
| 0x04 | **point cloud** | - | status + N x (x, y, z) int16 LE, µm (max 1600 points) |
| 0x05 | calibration (sticker) | step | **never** (stores geometry in the module) |
| 0x06 / 0x07 | point cloud mode set / get (RAM) | 0 normal, 1 ROI mode (resets the level to 0) | status / value |
| 0x08 / 0x09 | point cloud level set / get (RAM) | 0 all, 1 half, 2 quarter, 3 / 4 coarse, 5 = 1600 slots, one per sensor column, (0,0,0) where nothing was found | status / value |
| 0x0A / 0x0B | ROI set / get (only in point cloud mode 1) | x_min u16, x_max u16 (sensor columns 0..1600) | status / 4 bytes |
| 0x0C / 0x0D | stream mode set / get (stream off only, RAM) | 0 one capture per 0x04 (~5 frames/s), 1 continuous (~10.7/s, frames ~1 older) | status / value |
| 0x0E / 0x0F | coordinate mode set / get (init sets 1) | 1 | status / value |
| 0x10, 0x19, 0x1A | OTA firmware update | | **never** |
| 0x11 | reset | - | status |
| 0x12 | restore | - | **never** |
| 0x13 | laser on/off | 1 / 0 | status |
| 0x14 | fill light on/off | 1 / 0 | status |
| 0x15 / 0x16 | exposure set / get | u24 LE (default 1000, 0..20000; about 1.9 µs per unit, see below) | status / 3 bytes |
| 0x17 / 0x18 | gain set / get | u24 LE (default 1000) | status / 3 bytes |
| 0x1B | UART config | baud index (0 1.5M, 1 2M, 2 2.5M), flow control | **saved in the module's flash**: the middleware (fixed 1.5M) can't talk to it afterwards |
| 0x1C | module temperature (NTC next to the image sensor, ~50 ms) | - | status + float32 LE, C (nothing compensates for it) |
| 0x1D | serial number | - | status + 12 bytes ASCII |
| 0x1E | calibration parameters (read only) | - | status + 25 float32: laser plane a,b,c,d (camera frame, mm), R 3x3, T (mm), fx fy cx cy k1 k2 k3 p1 p2 (the distortion terms are never applied) |
| 0x1F | debug print (to the module's internal debug UART, not USB) | 0/1 | status |
| 0x20 | self test (stream off first; leaves laser and fill light off) | - | code: 0 ok, bit 0 laser weak, bit 1 light weak, 4 IR sensor error, 0xFF failed |
| 0x21 | point cloud in 2000-byte chunks | | |
| 0x55 | status | - or `01` | error bits (0 = ok); with the payload `01` also the fill light's and the laser's on/off state (GPIO), 1 byte each |
| 0x56 | IR picture capture | `type res` (type 0 **never**: YMODEM push, hangs; 1 raw, 2 JPEG) | status + size u24; stream must be off (status 4) |
| 0x57 | IR picture download | mode: 0 next chunk, 1 resend last, 2 done (frees it) | status + up to 2000 bytes |
| 0x58 / 0x59 / 0xAB | internal hang watchdog: set (**written to flash**) / get / hang on purpose | | 0x58 and 0xAB refused by the driver |
| 0xA0 / 0xA1 | auth challenge / key | - / 32 bytes | see below |
| 0xAA | set authorised flag | | sets the flag unchecked (debug backdoor) |

IR pictures: ~19.4 µm/pixel at scan height (1600x1200 = ~31 x 23 mm), image
column = printer -X, row = +Y on the K1 Max mount. The module encodes JPEGs
in software (~0.8 s per Mpixel); several 0x57 requests in flight download at
the full line speed (147 KB/s). Exposure (0..20000) and gain (1000..32000)
live in RAM only.

Before authentication the module only answers 0x55, 0xA0, 0xA1, 0xAA; it
doesn't answer anything else at all (no status), so after a module reset
with the USB port still open the driver sees a timeout and authenticates
again.
**Authentication** (no secret): 0xA0 answers `status, 8 bytes`; negate each
byte (`-b & 0xff`); bytes 0-3 = int32 LE `value`, 4-7 = 4 alphanumeric chars
`r`; key = `SHA256(str(value) + md5_hex_lowercase(r))`, sent with 0xA1 (reply
status 0 = ok). udev runs `cx_ai_crypto` for this at every enumeration; the
open driver does it itself.

**Init** (middleware order): 0x55 (must be 0), auth, 0x03, 0x1D, 0x0E = 1.
Then laser on (0x13 1), stream on (0x01), point clouds (0x04).

**Timing**: 0x04 waits for the next captured frame: ~140 ms until the reply
starts, ~60 ms for 9 KB at 1.5 Mbaud, so **~5 frames/s is the module's
limit** (direct: 4.98/s; through the middleware ~4.3/s). The module runs on
a 28.4 ms sensor tick: back-to-back frames come every 7 ticks (199 ms) at
level 0, 6 (170 ms) at level 1, 5 (142 ms) at level 2, 4 (114 ms) when the
frame is empty. A request that comes late slips the frame by a whole tick.
Exposure doesn't change the rate. ROI: 0x0A is refused (status 1, "current
mode is normal") until 0x06 sets point cloud mode 1, which resets the level
to 0; a centre window of 800 columns then gives 5.9 instead of 5.0 frames/s
in stream mode 0 (fewer points to process and send).

**Lens distortion is never corrected** (firmware: the undistortion routine
has no caller; each point is the column's ray x = (col - cx) / f cut with the
laser plane). With the development module's own calibration (0x1E: k1
-0.114, k2 0.372, k3 -0.423) that puts X along the line short by 0.02 mm at
+-5 mm from the line's middle, 0.11 mm at +-10 and 0.20 mm at +-15 (a 20 mm
distance reads 19.78 mm), whatever the plane; Z is off by a bow of 9 um at
the usual 25.6 mm and 25 um at 27 mm, if the stored plane is the physical
one. Not measured directly yet (it needs a printed ruler scanned at two
positions along the line); a host-side correction is possible (undistort
x = X / Z with the 0x1E k's, keep Z) but not implemented.

**Where the time goes** (firmware: `cmd_get_point_cloud`, `point_cloud_get`):
in stream mode 0 the 0x04 request arms one capture; the module waits for the
next sensor frame, finds the line (~65-70 ms), and only then sends the whole
reply. Sending takes 10 bits per byte at 1.5 Mbaud, ~6 bytes per point:
1520 points (level 0) ~61 ms, 760 (level 1) ~31 ms, 887 (a partly seen line
on a dark plate at exposure 1000) ~36 ms. That is why a frame's age when its
last byte arrives depends on the level and on how much of the line was
found (measured: 169 ms with 887 points, 199 ms with 1472), and why
lidar-direct.py also reports `t0`, when the reply's first bytes arrived:
the frame's age at `t0` doesn't depend on its point count.

**Exposure** (firmware `cam_sc2355cs_set_exposure`): exposure lines =
exposure x 72 / (HTS / 2), HTS 1704 in the streaming mode: 1000 = 84 lines.
With the measured 28.4 ms sensor frame of 1250 lines that is ~1.9 µs per
unit (1000 = 1.9 ms, 4000 = 7.7 ms, 8000 = 15 ms; the clock is inferred,
not read). The exposure ends at the same point of the frame whatever its
length, so a longer exposure starts earlier: a frame's window reaches
further back before its arrival. The register written next to it
(0x322E/F = VTS - height - lines) goes negative above exposure ~7700 (the
module accepts up to 20000); 8000 has been used without visible effect.
Measured on white PLA lines on black PEI: 1488 points at 4000, 1422 at 8000
(more saturation, fewer lines accepted).

**What a frame covers** (LIDAR_TIMING, fast Z ramps over the plate, times
taken by lidar-direct.py when the frame arrives from the module): level 0
~197..163 ms before arrival (median 178, sd 10 ms), level 1 ~163..120 ms.
Measure with fast ramps (5 mm/s): the laser hits at ~45 deg, so a Z move
also slides the line over the plate's texture, which reads as height noise
(at 0.5 mm/s it smeared the result to a ~190 ms wide window). Scans that
stand still only for that measured window still came out blurred: leave
generous still time after it (lidar.py does, up to the next row's deadline).

**Dwell scans locked to the frames** (lidar.py, direct driver): frames are
streamed back-to-back by lidar-direct.py (`prefetch`) and time-stamped in
Klipper's clock; rows are planned so the toolhead stands still for one
frame's window and moves to the next row in between: one frame per row,
0.2 s. 51 rows (Y 20 mm, 0.4 mm steps): 12-14 s, was 20-21 s; 0 rows missed
in 3 runs; matches a stop-mode scan of the same strip within the scan noise
(p05..p95 of the difference 18-31 um, two stop-mode-era scans: 26 um).
