# Measurements

## Stage 02: drivetrain on hardwood (2026-10-17)

Source: `s02_straight.txt`, `s02_straight2.txt`, `s02_creep.txt`, `s02_spin.txt`, `s02_spin2.txt`, and the tape and wheel numbers from the test sheet. Battery 11.9 V at the start, 11.8 V at the end. Sketch: `firmware/tools/s0_measure`.

### Distance per encoder tick

- **2.29 ticks per mm (0.437 mm per tick)**, counting the rear encoders' A channel on rising edges.
- From 14 tape-measured runs, fitted line `ticks = 2.296 x mm - 4`. The offset is near zero, so the tape and encoder data agree.
- Cross-check: wheel diameter 65 to 66 mm gives about 206 mm per turn, so about 471 ticks per wheel turn.
- Two runs sit off the line: PWM 185 (2.39) and PWM 160 (2.06). Most likely tape reading. Not repeated.

### Straight runs (2 s at constant PWM, then brake)

| PWM | Steady speed (ticks/s) | Steady speed (mm/s) | Coast after brake (mm) | Runs |
|---|---|---|---|---|
| 160 | 303 | 132 | 5 | 6 |
| 165 | 372 | 162 | 6 | 3 |
| 170 | 434 | 190 | 8 | 1 |
| 175 | 501 | 219 | 9 | 1 |
| 180 | 563 | 246 | 10 | 1 |
| 185 | 629 | 275 | 12 | 3 |
| 210 | 957 | 418 | 18 | 4 |
| 235 | 1273 | 556 | 25 | 3 |

- "Steady" is measured from 0.5 s to the brake, after the start-up ramp.
- Coast is the distance rolled after the brake command, from the encoders.
- Run to run, steady speed repeats within about 1%.
- The 0.1 V battery drop changed speed by about 1% (PWM 210 at the end of the session: 947 ticks/s against 957). Not worth a re-run.

### Creep

- PWM 160 started on the floor in 6 of 6 tries, both sides moving. The test started at 160, so the true floor breakaway may be lower.
- Optional follow-up: PWM 140, 145, 150, 155, three tries each, to find a slower creep for docking.

### Spin in place (2 s, then brake)

| PWM | Dir | Steady rate (deg/s) | Total turn, encoders (deg) | Total turn, by eye (deg) | Coast after brake (deg) |
|---|---|---|---|---|---|
| 170 | l | 57 | 114 | 110 | 2 |
| 180 | l | 76 | 152 | not recorded | 3 |
| 185 | l | 86 | 172 | 170 | 3 |
| 185 | r | 83 | 165 | 170 | 3 |
| 200 | l | 115 | 230 | 225 | 5 |
| 215 | l | 144 | 287 | 270 | 6 |

- All spins were smooth, including 170.
- Encoder angles use the saved 7.006 ticks per degree. They match the by-eye angles within about 6%, which supports that calibration.

### Proposed speed presets (for `docs/protocol.md`)

| Preset | PWM | mm/s | Coast (mm) |
|---|---|---|---|
| creep | 160 | 130 | 5 |
| slow | 185 | 275 | 12 |
| med | 210 | 420 | 18 |
| fast | 235 | 555 | 25 |

These are open-loop numbers. Stage 06 adds the speed controller, which targets the mm/s values directly.

### Open items found in the logs

1. **Encoder left/right labels (resolved).** The logs showed the "left" counter going negative in a left spin. Hand-turning each wheel (wheels up) found the cause: the encoders are on the rear motors and the labels are swapped. "LF" (GPIO 34/35) is the rear right motor, "RF" (GPIO 36/39) is the rear left. Motors and spin directions are correct (`s ... l` turns the car counter-clockwise). Fixed in software from stage 05: real names RL and RR, sign set so forward counts up. No rewiring. The numbers above use magnitudes and stay valid.
2. **Encoder spikes at motor start.** In 4 of 32 runs one counter jumped 10 to 28 ticks in the first 20 ms (for example run 16, right counter +28 then back down). Too fast to be real motion. Likely electrical noise when the motors switch on. About 12 mm worst case. To filter in stage 06.
3. **Short ToF dips while driving.** Single readings of 400 to 900 mm appear for one or two frames with nothing that close ahead (for example run 1 at 240 ms: 501 mm). Harmless with today's 150 mm Tier 0, but a speed-scaled Tier 0 in V2.1 could stop on them. To handle in stage 06 (require two frames in a row).
4. Left counter reads 1.5 to 3% more than right in straight runs (8% at PWM 160). The car looked straight by eye. The speed controller in stage 06 corrects this.

## Stage 03: camera and ToF mount (2026-10-18)

- ToF and camera share one bracket on the front of the chassis, faces in the same vertical plane. ToF above, camera below.
- ToF orientation unchanged: USB-C down, connector on the back, columns map left to right.
- **ToF height: 12 cm** above the floor. Has its own tilt adjustment, tilted **up about 17 to 18 degrees** (phone level on the board read -17 to -18). Cross-check: with the sensor's roughly 60 degree vertical view, the bottom edge points about 12 degrees below horizontal, which meets the floor about 0.55 m ahead from 12 cm up. That matches row 7.
- **Camera center height: 8.7 cm** above the floor. Mounted vertical (no tilt).
- Clearance check (`g`, open floor ahead): no zone blocked by the camera.
- Floor in the grid at the final angle: row 7 reads the floor at about 0.5 to 0.65 m across all columns (ignored by `IGNORE_BOTTOM_ROWS = 1`). Row 6 reads about 2.1 to 2.3 m. Whether that is floor at a grazing angle or the object ahead, it is far beyond any stop distance, so it is harmless.
- Rule for later remounts: row 6 must read above about 1000 mm on open floor. Below that, tilt the ToF up a notch.

Final grid:

```
row 0:  4000  4000  3014  4000  4000  4000  4000  4000
row 1:  4000  4000  4000  4000  4000  4000  4000  4000
row 2:  4000  4000  4000  4000  4000  4000  4000  4000
row 3:  4000  4000  4000  4000  4000  4000  4000  4000
row 4:  2300  2331  2358  2404  4000  4000  2504  2531
row 5:  2198  2271  4000  2302  2328  4000  2364  2412
row 6:  2103  4000  2150  2197  4000  2156  2268  2274
row 7:   553   562   570   646   611   580   541   498
```

## Stage 03: Pi 5 power on the USB-C power bank (2026-10-18)

- Bank label: 5 V / 3 A. The Pi reads the advertised limit as 3000 mA (`/proc/device-tree/chosen/power/max_current`), so USB devices are capped at 600 mA total. One camera fits.
- Load test: camera streaming (ffmpeg) plus all 4 CPU cores at 100% (stress-ng) for 10 minutes.
- Result: `throttled=0x0` for the whole run. Pi input (`EXT5V_V`) held steady at 4.87 to 4.90 V, no drift over 10 minutes.
- Verdict: works, with a thin margin. The Pi flags undervoltage at about 4.63 V, so there is roughly 0.25 V of headroom. Fine for stages 03 to 12.
- Planned upgrade (not blocking): a dedicated 5 V / 5 A buck for the Pi fed from the 3S battery, first candidate the Geekworm Pi 5 5V/5A PD module (screw-terminal input). Recheck with the same test after any power change, and if the bank ever shows a non-zero `throttled`.

## Stage 03: camera (2026-10-18)

Camera: Innomaker U20CAM-1080p-S1, 120 degree lens, USB ID 0c45:6366. Opened through `/dev/v4l/by-id/usb-Innomaker_Innomaker-U20CAM-1080p-S1_SN0001-video-index0` (stable across boots; `/dev/video0` today). OpenCV 4.10 from apt (`python3-opencv`), no venv.

### Resolution: 640x360 MJPG at 30 fps

- The camera offers MJPG at 30 fps in every size up to 1920x1080, and YUYV at 30 fps only at 640x480 and 640x360.
- The sensor is 16:9. **The 4:3 modes (640x480, 800x600, 1280x960) crop about 25% off the sides**: the same vertical view, but only about 71 degrees across instead of about 98. Found by comparing the same scene in all six modes.
- 640x360 is the widest small mode, so it is the working resolution (`pi/tools/camera_common.py`).

### Capture and power soak (`pi/tools/camera_check.py`)

| Run | Size | Time | Frames | fps | Failed reads | Dropped | throttled | CPU temp |
|---|---|---|---|---|---|---|---|---|
| `20261018-090000-s03` | 640x480 | 10 min | 17,686 | 29.5 | 0 | 4 (see below) | 0x0 throughout | 52.7 to 55.4 C |
| `20261018-090200-s03` | 640x360 | 1 min | 1,755 | 29.5 | 0 | 0 | 0x0 throughout | 54.3 to 56.0 C |

- fps is per 10 s window after the first, which reads 28.0 because the camera takes about 0.5 s to start.
- The 4 "dropped" frames came in two pairs, each right after a log line that was written about 100 ms late. Both windows still delivered a full 295 to 296 frames. Most likely the tool's own `vcgencmd` call stalled the loop and the camera buffered the frames. Lesson for the 10 Hz controller: no slow blocking calls in the capture loop.

### Field of view and what the camera sees

- Top edge of the image: clear, no ToF board or bracket in view.
- Bottom edge: clear, no part of the car in view. (An earlier frame showed a brown band at the bottom; that was the table edge, not the chassis.)
- From the calibration (fisheye model): **97.7 degrees horizontal, 51.5 vertical, 121.7 diagonal**. The diagonal matches the "120 degree" on the box.
- The optical center sits about 36 px below the image center (cy 216.5 of 360). The same offset shows at 640x480 (53 px of 480), so it is the lens, not the fit. The camera sees **31 degrees up and 20 degrees down** from its axis, 51 left and 47 right.
- With the camera 87 mm high and its axis level, **the closest floor in view is about 240 mm ahead of the lens**. Floor at 300 mm is image row 331, 500 mm row 287, 1 m row 252, 2 m row 234. So ground-plane distance works from about 0.25 m out and gets coarse beyond about 1.5 m (under 20 rows per metre). Docking at 50 to 100 mm has to use the ToF. These rows assume a level axis; a small tilt moves them. It is not level: see "Camera pitch (2026-10-31)" below (the axis points 2.85 degrees up; the closest floor is about 289 mm, and 1 m sits at row 272).

### Lens calibration (`pi/tools/calibrate_lens.py`)

- Pattern: `docs/checkerboard_9x6_25mm.svg`, 10 x 7 squares of 25.0 mm (9 x 6 inner corners), printed at 100%.
- Run `20261018-090300-s03`: 20 photos, all 20 taken with the live view and auto capture, 0 misses. Corners reached x 9 to 616 and y 21 to 320 of the 640x360 image.
- Result in `pi/config/camera_calibration.yaml`. Model used: **fisheye**.

| Model | Reprojection error (px) | fx, fy | cx, cy | Diagonal FOV it implies |
|---|---|---|---|---|
| standard (5 terms) | 0.462 | 411.4, 410.9 | 327.3, 213.4 | 96.8 (wrong) |
| rational (8 terms) | 0.448 | 411.8, 411.2 | 329.9, 213.9 | 96.5 (wrong) |
| **fisheye (4 terms)** | **0.450** | **411.8, 411.1** | **331.0, 216.5** | **121.7** |

- All three fit the board area equally well (0.45 to 0.46 px), so the error alone cannot choose. The two pinhole models get the image corners wrong (about 97 degrees diagonal), the same way they did on synthetic photos from a known lens in `pi/tools/test_calibrate_lens.py`. The fisheye model gets them right. The rational model's coefficients are also very large (k1 about 17), a sign of overfitting.
- Cross-check with the 640x480 calibration (`20261018-090100-s03`, fx 543): the 4:3 mode uses 1440 sensor columns and 640x360 uses all 1920, so fx should scale by 0.75, giving 407. Measured 411.8, within about 1%.
- Worst photo 1.2 px (frame `389150`). Undistorted frames are in the run folder (`undistorted.jpg`, `compare.jpg`). Straight lines come out straight.
- Lesson from the first attempts: 34 of 54 and then 7 of 10 tries failed because part of the board was out of the camera's view, which the person holding it could not see over SSH. The live view (`http://<pi-hostname>.local:8080` while the tool runs) fixed that.

## Stage 08 risk check: YOLO frame rate on the Pi 5 (2026-10-22)

Tool: `pi/tools/yolo_bench.py` in its own venv (`~/venvs/yolo`: ultralytics 8.4.183, torch 2.14.1, onnxruntime 1.31.0, ncnn 1.0.20261020). Speed only, not accuracy. The vision module is not written.

Conditions, and what they mean:

- **Not the live camera.** The U20CAM was unplugged (no USB device) and the room was dark. Each frame is one of 32 real 640x360 frames the U20CAM saved in stage 03 (mostly checkerboard photos), decoded from JPEG every frame, which is about the work of decoding one MJPG frame from the camera. The network does the same work whatever the image shows; only postprocess (under 2 ms) grows with the number of detections (1.5 to 1.9 per frame here). Detection quality on our objects is not measured: that needs lit scenes with the real targets (stage 08).
- Input 384x640 (640x360 letterboxed to a multiple of 32), COCO weights as downloaded, one process, nothing else running. Pi 5 16 GB on a 5 A supply (`max_current` 5000), stock cooler as fitted, 57 C at the start.
- PyTorch runs used 4 threads (torch picked 1 on its own).

### 30 s each, uncapped

| Model | PyTorch (fps) | ONNX Runtime (fps) | NCNN (fps) | NCNN CPU (cores) | Max temp (C) |
|---|---|---|---|---|---|
| yolo11n | 5.7 | 9.8 | 18.7 | 3.3 | 71.6 |
| yolov8n | 6.2 | 9.4 | 20.4 | 3.5 | 73.3 |
| yolo26n | 5.8 | 11.2 | **22.1** | 3.5 | 72.2 |

Run folders `~/runs/*-s08yolo` (summary.json each). ONNX ran the hottest (75 to 80 C) for half the speed of NCNN.

### 5 minutes, yolo26n NCNN

| Run | fps | Slowest 10 s window | Inference (ms) | CPU (cores) | Temp (C) | throttled |
|---|---|---|---|---|---|---|
| Uncapped, 300 s | 19.1 | 18.4 | 44 to 48 | 3.3 | 68.9 to 74.9 | 0x0 throughout |
| Capped at 10 fps, 60 s | 10.0 | 9.95 | | 1.7 | up to 66.1 | 0x0 |

The uncapped 5-minute rate (19.1) sits below the 30 s run (22.1): the Pi was already warm, and the clock stayed at 2400 MHz, so it is not throttling.

### Recommendation for stage 08

- **yolo26n, exported to NCNN, 384x640 input, run at 10 fps.** That gives the 10 Hz controller a fresh detection each cycle with about 2 of the 4 cores left for robotd, the controller and Claude Code, and runs cool (66 C). yolov8n NCNN is the fallback if yolo26n's detections turn out worse on our objects. All three are within 15% of each other.
- Stay off PyTorch on the Pi (6 fps at 3 cores) and ONNX Runtime (half NCNN's speed, hottest).
- Risk is low: even uncapped for 5 minutes there was no throttling and 19 fps. Still open: detection quality on the real targets in normal light, the live camera's capture cost (rerun below), and the power bank (these runs were on a 5 A supply; the bank gives the Pi 3 A).
- Re-check with the camera, room lit: `~/venvs/yolo/bin/python pi/tools/yolo_bench.py --model yolo26n --format ncnn --seconds 300 --camera`.

## Car dimensions (measured by Prasad, 2026-10-24)

| What | mm |
|---|---|
| Length | 238 |
| Width | 225 |
| Wheelbase | 172.5 |
| Rear axle to the front-most point (the front tyres) | 205 |
| ToF face behind the front-most point (ToF on the centre line) | 50 |
| Camera lens behind the front-most point | 35 (so 170 ahead of the rear axle) |

In code: `tags.CAMERA_AHEAD_MM` 170, `worldmap.REAR_AXLE_TO_FRONT_MM` 205, `gototag.TOF_SETBACK_MM` 50,
`pivot_clearance.MEASURED`. Every go_to_tag gap is to the front tyres: a ToF reading minus 50, or the camera
distance minus 35. The DOCK final's `UNTIL` threshold is the stand-off plus 50 (`UNTIL 125` for go_home's 75 mm).

- The ESP32's docking-mode Tier 0 (`DOCK_HARD_STOP_MM`) was 40 mm on the ToF, set when the setback was thought to be
  5 mm: with 50 mm it could only fire after contact. Raised to 80 in fw 2.1.3-s06cde (2026-10-24): it fires with
  the tyres about 30 mm from the face, a backstop behind the UNTIL threshold (125 for a 75 mm stand-off).

## Pivot clearance: how much closer the front gets during a pivot (2026-10-23, redone with the measured car 2026-10-24)

From `python3 pi/tools/pivot_clearance.py` with the dimensions above. A floor session run ID instead uses its
`f_setup` measurements.

Method: the car as its bounding box (conservative), pivoting about the midpoint between the axles, and again with
that point 20 mm further forward (skid-steer pivots wander; forward is the worse case). For each angle, how far the
furthest-forward point of the box gets past the front-most point at rest. Worst case for small turns is
`sqrt(a^2 + (W/2)^2) - a`, with `a` the pivot to the front-most point and `W` the width.

| Pivot point | Reach past the front, turns up to 90 deg | Up to 180 deg | ToF must read more than (reach + setback + 30 mm) |
|---|---|---|---|
| axle midpoint (a = 119 mm) | 45 mm (at about 45 deg) | 45 mm | 125 mm / 125 mm |
| 20 mm forward (a = 99 mm) | 51 mm | 80 mm | 131 mm / 160 mm |

- Today's rule (Tier 0 applies to a pivot, as in step 07: 150 mm on one frame, the speed-scaled threshold on two)
  keeps at least 150 mm. That covers turns up to 90 degrees with the 30 mm margin and about 20 mm more. A turn past
  90 degrees about a pivot point that has wandered forward needs 160 mm with the margin, 130 mm without, so 150 mm
  leaves 20 mm of the 30 mm margin there. With the old estimated 5 mm setback this had 35 mm to spare. Accepted
  2026-10-24, no change; the pivot rule is decided after the wheel swap.
- The ToF sees about 30 degrees either side of straight ahead. A front corner sweeps outside that cone at the start
  of a pivot, so something low and off to the side (a chair leg at 45 degrees) is not covered by this number.

- Decided 2026-10-25 (demo2): `turn` through the control socket now needs the ToF minimum at least 160 mm (the
  number above for turns past 90 degrees with the margin). Tier 0 on the ESP32 is unchanged (150 mm).

## Camera pitch (2026-10-31)

The camera reads tag 10's centre (measured 280 mm up) low: 199 to 200 mm at 1.63 to 1.68 m and 121 to 125 mm at 3.1
to 3.2 m (detections.jsonl `height_mm`, runs 20261031-090400, 205402, 210358, 210434 and 210539, the car on its
stand, still; robotd used a camera height of 90.0 on set B). The camera's view axis points **2.85 +/- 0.2 degrees
above level**. By eye the mount looks straight, so this is a small mount or optical offset; it is not to be bent.

- Fit: each run's mean tag elevation in the camera frame (0.57 to 3.85 deg, sd 0.02 to 0.03 deg per run) against
  the true one from the tag's own distance and 280 mm. With the camera at 90 mm: 2.83 (near runs 2.80, far 2.86).
  Fitting the camera height as well: 2.91 deg and 86.9 mm (rms 0.06 deg). The height is only weakly pinned (+/- 6
  mm for a 3% distance error), so this cross-check of 90 is fair but not a measurement.
- Uncertainty: the tag's true distance (the tape and the tag disagree by 76 to 94 mm, about 3%) moves it by +/- 0.16,
  the tag centre height +/- 5 mm by +/- 0.15. 2.85 +/- 0.2 covers all of it.
- Pitch or optical centre (cy): not separable from these data. Both tags sit within 30 px of the image centre row,
  where a pitch of 2.85 deg and the calibration's cy being 20.4 px too high (237 instead of 216.5) move the picture
  the same way, within 0.03 px. They give the same ground-plane distance within 2 mm on the axis from 0.5 to 2 m too,
  so one number covers both. A calibration with cy off by 20 px is unlikely (rms 0.45 px over 20 photos), so a mount
  tilt of about 3 deg is the likelier cause.
- The 2026-10-26 floor note (tag 10 stayed in view down to about 36 cm, where 55 to 80 cm was expected) agrees: the
  lens model with the pitch keeps the whole tag (centre 280, camera 87 on set A) in view down to 404 mm from the
  lens, a gap of 369 mm; level, it would be 415. The 55 to 80 cm came from the 22.8 deg estimate (`VFOV_UP_DEG`),
  which assumed a level camera; the lens gives 31.3 deg above the axis, now used.
- Setting: `camera_pitch_deg: 2.85` in `pi/config/wheels.yaml` (next to the camera height), read by
  `wheels.camera_pitch_deg()`. `robot/lens.py` turns every pixel ray into the level frame (ground plane, bearings),
  `robot/tags.py` turns the tag solution (distance, height, pose), and `robot/gototag.py` (the raised-tag cut-off,
  robotd's `lost_at_gap`) adds it. The camera calibration file is unchanged.
- Effect on the ground plane, an orange's middle straight ahead (camera 90 mm, set B):

| From the front tyres | Lens to the orange | Image row | Before (level) | After (2.85 up) | After at 2.65 / 3.05 |
|---|---|---|---|---|---|
| 0.5 m | 535 | 304.9 | 409 (-23%) | 535 | 524 / 547 (+/- 2%) |
| 1.0 m | 1035 | 272.5 | 655 (-37%) | 1035 | 995 / 1079 (+/- 4%) |
| 1.5 m | 1535 | 260.9 | 828 (-46%) | 1535 | 1448 / 1633 (+/- 6%) |
| 2.0 m | 2035 | 255.1 | 955 (-53%) | 2035 | 1886 / 2210 (-7 / +9%) |

  One pixel row is 8 mm at 0.5 m, 29 at 1 m, 62 at 1.5 m and 107 at 2 m. The closest floor in view is now 289 mm
  from the lens on the centre column (was 246 level; `lens.MIN_GROUND_MM` 290).

## demo2 geometry estimates (2026-10-25, from the measured car; not yet checked on the floor)

Numbers the demo2 code uses, worked out from the dimensions above. Tomorrow's test sheet (docs/demo2_test_sheet.md)
checks them; results go in the table at the end.

- **Raised home tag**: the camera loses a tag when its top edge is more than about 22.8 degrees above the camera axis
  (`gototag.VFOV_UP_DEG`, from Prasad's estimate that tag 10 raised to 300 mm drops out at about 70 cm: atan(294 /
  700)). For tag 10 (163 mm) with its centre 300 mm up and the camera 87 mm up, that is a camera distance of about
  700 mm, a front gap of about 665 (controller.log `lost_at_gap`). Tag distances are horizontal (the camera is level):
  a rendered tag 300 mm up through the lens model reads 806 / 1515 / 2522 mm at 802 / 1501 / 2501 horizontal, and a
  centre height of 301 to 303 mm.
- **Low boxes and the ToF**: row 6 (the lowest the firmware uses) spans about -5 to +2.5 degrees from 120 mm up, so a
  box lower than the ToF shows only while it is more than (120 - height) / tan 5 degrees away: a 90 mm box from about
  343 mm, a 110 mm box from about 115 mm. Anything at least 120 mm tall shows at every distance.
- **Arc clearance** (robotd `arc_reach_mm`: the bounding box turning about a centre level with the rear axle, or with
  the axle midpoint 20 mm forward, the larger): how far the outline reaches past the front, and the ToF minimum the
  arc needs (reach + 50 setback + 100 margin).

| Arc | Reach past the front | ToF must read more than |
|---|---|---|
| radius 300, 30 deg | 193 mm | 343 mm |
| radius 300, 90 deg or more | 325 to 336 mm | 475 to 486 mm |
| radius 400, 360 deg | 432 mm | 582 mm |
| radius 500, 90 to 360 deg | 521 to 529 mm | 671 to 679 mm |

- **Arc time**: one command may run 20 s at most on the ESP32 (path at the preset x 2 + 1.5 s, capped), so robotd
  refuses arcs whose outer-wheel path takes over 17 s: at slow, a circle up to about radius 570; at creep no full
  circle at radius 300 or more.
- **Inner wheel on a circle**: at radius 400 and slow, the inner wheel's target is 275 x (400 - 175) / (400 + 175) =
  108 mm/s, under creep. Expect the circle to come out wider than asked (protocol.md, ARC).

| Check (demo2 test sheet) | Expected | Measured 2026-10-26 |
|---|---|---|
| turn 90 / 180 / 360 heading error (floor) | within 5 deg | |
| circle radius 400: back to the start mark | within 150 mm | |
| raised tag: gap where the camera lost it | 550 to 800 mm | |
| raised-tag go_home: front tyres to the box face | 50 to 100 mm | |
| fixed path: front tyres to the box face at the end | 750 to 950 mm | |

