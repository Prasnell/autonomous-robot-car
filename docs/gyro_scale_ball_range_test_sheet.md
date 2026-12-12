# Gyro scale and ball range: moved (2026-11-15, folded in 2026-11-17)

Both parts now run inside the evening session, docs/stage7_nav_test_sheet.md:

- Part A, the gyro scale Check drive, is dropped. fw 2.4.4-gscale is flashed and `IMU SCALE 0.994` is saved on the
  car. Every stage 7 trip followed by go_home ends at tag 10, and `check_s7_navigation.py` reports the heading and
  position error there per metre driven against the same anchors-off baseline (session 20261114-090000: fw 2.4.1,
  gyro scale 1.0), WARN and not FAIL. That measures the scale on drives stage 7 needs anyway, without a separate
  65 m drive and its three island laps of pivots (the tyres are wearing).
- Part B, the ball range ladder (hardwood, then tile, robotd down), is steps 1 and 2 of that sheet, with its pass
  marks.

`check_gyro_scale.py` stays for a future full Check drive (exit_criteria.yaml `gyro_scale`; one drive against one
drive, so a PASS says the scale did not hurt and the heading closed within the mark, not that 0.994 is proven):

| Criterion | Pass mark |
|---|---|
| firmware | the drive's robotd run saw fw `min_fw` or later with gscale equal to `scale` |
| same route | the trail within `route_len_frac` of the baseline's length, at least `min_home_visits` visits to tag 10 |
| heading | loop closure heading at tag 10 at most `loop_closure_max_deg`, and no worse than the baseline's |
| loop closure | the loop closure distance no worse than the baseline's |
| repeat passes | the repeat passes' p90 separation no worse than the baseline's |

`IMU SCALE 1.000` puts the default back (the ESP32 console, any time the car is still).
