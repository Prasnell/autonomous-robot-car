# Bill of materials

Every part from the hardware facts in `CLAUDE.md`. Plug-in connectors as much as possible, limited soldering. 

Links for every part are coming with the P3R3 parts kit. Until then, the part names and notes are enough to source them

| Part | Qty | Notes | Link |
|---|---|---|---|
| Raspberry Pi 5 | 1 | Runs robotd, the camera, YOLO and the agent. 8 GB recommended. | coming soon |
| microSD card, 64 GB or more | 1 | Raspberry Pi OS 64-bit. | coming soon |
| USB-C power bank for the Pi (5 V, 5 A PD) | 1 | The Pi has its own power; wall power on the bench. | coming soon |
| ESP32 dev board: ELEGOO ESP32-WROOM-32, 30-pin DevKitC, CP2102, USB-C | 1 | The executor. ESP32 Arduino core 3.x. | coming soon |
| JGA25 geared DC motors with encoders | 4 | Encoders are read on the two rear motors only. | coming soon |
| DRV8871 motor driver board | 2 | One per side (left pair, right pair). Inputs on GPIO 25 / 26 and 27 / 33. | coming soon |
| 3S LiPo battery (11.1 V) | 1 | Motor power. Keep a power switch within reach. | coming soon |
| LM2596 buck converter | 1 | 3S down to 5 V for the ESP32. All grounds common. | coming soon |
| Power switch or cut-off for the motor battery | 1 | The last safety layer: in reach whenever the wheels can touch the floor. | coming soon |
| 10 kOhm resistors (pull-ups) | 4 | Encoder A / B lines on GPIO 34 to 39 (input-only, no internal pull-ups) to 3V3. | coming soon |
| DFRobot SEN0628 8x8 matrix ToF sensor (I2C 0x33) | 1 | Forward-facing, tilted up about 17.5 deg; Tier 0 reads it. | coming soon |
| Adafruit LSM6DSOX 6-DoF IMU (I2C 0x6A) | 1 | Gyro heading. On the ToF's I2C bus. | coming soon |
| USB camera, 640x360 MJPG at 30 fps, fisheye lens | 1 | Calibrate with `pi/tools/calibrate_lens.py`. | coming soon |
| Camera and ToF bracket | 1 | Holds both on the chassis centre line. | coming soon |
| USB speaker (for example a UACDemoV1.0 class device) | 1 | Piper voice, owned by robotd. Optional. | coming soon |
| Wheel set C: REV DUO 90 mm wheels, omni fronts, traction rears | 1 set | The fitted set; pivots about the rear axle. | coming soon |
| Wheel set B: 75 mm soft rubber wheels | 1 set | The fallback set. | coming soon |
| 4WD chassis plate (about 260 x 215 mm with set C) | 1 | Any plate that takes four JGA25 motors. | NA |
| Dupont jumper wires and plug-in terminal blocks | 1 kit | Pi pin 8 (TX) to GPIO 16, pin 10 (RX) to GPIO 17, pin 6 to GND. | coming soon |
| Printed AprilTags (tag36h11, 163 mm) | 4 | `docs/tags/`: 10 at home, 11 to 13 as anchors. Print at 100%. | NA |
| Light-coloured tissue boxes | 2 or 3 | Test props for the floor sheets. | NA|
