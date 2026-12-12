# Bill of materials

Every part from the hardware facts in `CLAUDE.md`. Plug-in connectors only: nothing needs soldering. Replace each
LINK_HERE with where you bought it.

| Part | Qty | Notes | Link |
|---|---|---|---|
| Raspberry Pi 5 | 1 | Runs robotd, the camera, YOLO and the agent. 8 GB recommended. | LINK_HERE |
| microSD card, 64 GB or more | 1 | Raspberry Pi OS 64-bit. | LINK_HERE |
| USB-C power bank for the Pi (5 V, 5 A PD) | 1 | The Pi has its own power; wall power on the bench. | LINK_HERE |
| ESP32 dev board: ELEGOO ESP32-WROOM-32, 30-pin DevKitC, CP2102, USB-C | 1 | The executor. ESP32 Arduino core 3.x. | LINK_HERE |
| JGA25 geared DC motors with encoders | 4 | Encoders are read on the two rear motors only. | LINK_HERE |
| DRV8871 motor driver board | 2 | One per side (left pair, right pair). Inputs on GPIO 25 / 26 and 27 / 33. | LINK_HERE |
| 3S LiPo battery (11.1 V) | 1 | Motor power. Keep a power switch within reach. | LINK_HERE |
| LM2596 buck converter | 1 | 3S down to 5 V for the ESP32. All grounds common. | LINK_HERE |
| Power switch or cut-off for the motor battery | 1 | The last safety layer: in reach whenever the wheels can touch the floor. | LINK_HERE |
| 10 kOhm resistors (pull-ups) | 4 | Encoder A / B lines on GPIO 34 to 39 (input-only, no internal pull-ups) to 3V3. | LINK_HERE |
| DFRobot SEN0628 8x8 matrix ToF sensor (I2C 0x33) | 1 | Forward-facing, tilted up about 17.5 deg; Tier 0 reads it. | LINK_HERE |
| Adafruit LSM6DSOX 6-DoF IMU (I2C 0x6A) | 1 | Gyro heading. On the ToF's I2C bus. | LINK_HERE |
| USB camera, 640x360 MJPG at 30 fps, fisheye lens | 1 | Calibrate with `pi/tools/calibrate_lens.py`. | LINK_HERE |
| Camera and ToF bracket | 1 | Holds both on the chassis centre line. | LINK_HERE |
| USB speaker (for example a UACDemoV1.0 class device) | 1 | Piper voice, owned by robotd. Optional. | LINK_HERE |
| Wheel set C: REV DUO 90 mm wheels, omni fronts, traction rears | 1 set | The fitted set; pivots about the rear axle. | LINK_HERE |
| Wheel set B: 75 mm soft rubber wheels | 1 set | The fallback set. | LINK_HERE |
| 4WD chassis plate (about 260 x 215 mm with set C) | 1 | Any plate that takes four JGA25 motors. | LINK_HERE |
| Dupont jumper wires and plug-in terminal blocks | 1 kit | Pi pin 8 (TX) to GPIO 16, pin 10 (RX) to GPIO 17, pin 6 to GND. | LINK_HERE |
| Printed AprilTags (tag36h11, 163 mm) | 4 | `docs/tags/`: 10 at home, 11 to 13 as anchors. Print at 100%. | LINK_HERE |
| Light-coloured tissue boxes | 2 or 3 | Test props for the floor sheets. | LINK_HERE |
