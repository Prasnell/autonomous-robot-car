# P3R3: a Raspberry Pi robot car driven by an LLM agent

P3R3 is a small four-wheeled robot car. You talk to it ("go to the island", "find the ball", "go home") and an LLM
agent on the car decides what to do. Code on the car does the driving. A Raspberry Pi 5 with a camera runs the robot
stack and the agent, and an ESP32 runs the motors and the safety reflexes.

Video: https://youtu.be/P0UsmZvmjVk

What it does today (V2.1): it maps a house by being driven round it once, names the rooms and furniture from the
camera frames, drives to a named landmark or AprilTag, docks 50 to 100 mm from an object, finds a ball, and drives
home to its tag on the wall. It drives only; an arm is planned for 3.0.

## The four layers

| Layer | Runs on | Speed | Job |
|---|---|---|---|
| Strategist | the Pi: any MCP-capable agent (I use Claude Code) | seconds per decision | Picks the intent ("go to the island"), calls one behaviour through MCP tools, tells you what it is doing. It never plans geometry. |
| MCP server | the Pi: `pi/mcp_server.py` | per call | The only way a model reaches the robot. Tools such as `go_to_landmark`, `go_home`, `find_ball`, `get_world_state`, `stop` (docs/mcp.md). Nothing else in `pi/` depends on a model. |
| Local controller | the Pi: `pi/robotd.py` and `pi/robot/` | about 10 Hz | Owns the serial link, the map and the camera (AprilTags, YOLO). Its behaviours own paths, margins and speeds: go_home, go_to_tag, go_to_landmark, approach_object, find_ball, teleop and the mapping drive. |
| Executor | the ESP32: `firmware/robot_v21/` | about 1 ms | Speed control per side, wheel odometry and gyro pose, the Tier 0 reflex stop on the ToF sensor, and the watchdog. |

The MCP server speaks the standard Model Context Protocol over stdio, so any agent that can use MCP tools can drive
the car. `pi/strategist/` holds the agent's instructions and its MCP config.

## Safety invariants

These live on the ESP32 and hold whatever the Pi or the agent says:

- **Tier 0 reflex stop**: the ESP32 stops the motors when the forward ToF sensor reads closer than a speed-scaled
  threshold. Docking lowers it for one command, at creep speed only.
- **Watchdog**: the Pi sends a heartbeat every 100 ms; 500 ms of silence stops the car until the Pi asks again.
- **Below the main loop**: a timer interrupt forces the motor pins LOW if the firmware's loop stalls, and the task
  watchdog reboots it. Reset and boot leave the motor driver inputs LOW.
- **Backward moves are capped at 150 mm per command**, on the ESP32 (the ToF looks forward only).
- **STOP and BRAKE always preempt**, and a new command cancels the one in flight.

None of this replaces a power switch within reach. Keep one in hand whenever the wheels can touch the floor.

## Quick start in simulation (no hardware)

Everything above the ESP32 runs against a fake ESP32 (`pi/sim/fake_esp32.py`) and a simulated world with a simulated
camera. Python 3.11 or newer, Linux or macOS:

```bash
git clone <this repo> && cd <repo folder>
python3 -m venv ~/venvs/robot
~/venvs/robot/bin/pip install -r pi/requirements-pi.txt -r pi/requirements-robot.txt

# every offline test, one file at a time (about 25 minutes; the fake ESP32 suites are timing-sensitive)
~/venvs/robot/bin/python pi/tools/run_tests.py

# one trip in the simulated house: robotd, the fake ESP32 and a simulated camera drive to the island's
# door face (tag 13) and back home to tag 10
~/venvs/robot/bin/python pi/test_navigation.py fake island /tmp/p3r3_sim
```

The simulated house is `pi/fixtures/house_graph.json`, a made-up home of three rooms written by
`pi/fixtures/make_house.py`. To poke at robotd by hand:

```bash
~/venvs/robot/bin/python pi/sim/fake_esp32.py --link /tmp/fake_esp32 &
~/venvs/robot/bin/python pi/robotd.py --port /tmp/fake_esp32 --state-dir /tmp/robot_state --runs-dir /tmp/runs --voice off &
~/venvs/robot/bin/python pi/tools/robotctl.py --state-dir /tmp/robot_state status
~/venvs/robot/bin/python pi/tools/robotctl.py --state-dir /tmp/robot_state stop
```

Every operation robotd accepts is in `docs/control.md`.

## Hardware quick start

Parts: `docs/bom.md`. Wiring and pins: the hardware facts in `CLAUDE.md` (motor driver inputs only on pins with no
boot role; encoders need 10k pull-ups; the Pi's UART is `/dev/ttyAMA0`).

1. **Firmware.** In `firmware/robot_v21/`, copy `secrets.h.example` to `secrets.h` and set your Wi-Fi name, password
   and an OTA password of your own (the build stops if `OTA_PASSWORD` is missing; there is no default). Build with the
   Arduino IDE or arduino-cli for the ESP32 Dev Module (ESP32 core 3.x) and flash it. `secrets.h` is gitignored.
2. **Pi.** Raspberry Pi OS (64-bit) on a Pi 5. Clone the repo to `~/llm-robot-car`, make the venv as above, and
   enable the UART (`/dev/ttyAMA0`, never `/dev/serial0`).
3. **Camera.** Calibrate the lens with `pi/tools/calibrate_lens.py` (printed checkerboard), or keep the shipped
   calibration if you use the same 640x360 fisheye USB camera.
4. **Tags.** Print the AprilTags in `docs/tags/` at 100%. Tape tag 10 on a wall at the car's home: it is the map's
   origin.
5. **Bench first.** `pi/tools/link_test.py --port /dev/ttyAMA0` checks the serial link and the watchdog. Then follow
   the test sheets in `docs/` in order, wheels up only where a sheet says so.
6. **The agent.** `pi/strategist/.mcp.json` starts the MCP server. It needs absolute paths: replace `<user>` in
   `/home/<user>/venvs/robot/bin/python` and `/home/<user>/llm-robot-car/pi/mcp_server.py` with your Pi user name
   (`echo $HOME` on the Pi). Then start your agent in `pi/strategist/` (`pi/tools/demo_up.sh` does the whole demo:
   robotd, the voice adapter and the agent in tmux).

Examples in the docs use `pi@<pi-hostname>.local`: put your own user and host name there.

## Repository layout

| Path | What |
|---|---|
| `firmware/robot_v21/` | The ESP32 firmware (Arduino, C++): protocol, motion, Tier 0, gyro, pose, wheel sets, failsafe. Every constant in `config.h`. |
| `firmware/reference/` | Earlier standalone sketches, kept for reference. |
| `pi/robotd.py` | The long-running controller: serial link, map and mission files, voice, the control socket. |
| `pi/robot/` | The robot stack: bridge, protocol, pose filter, vision and tags, behaviours, mapping, house graph, drift correction. |
| `pi/mcp_server.py` | The MCP server the agent uses. |
| `pi/voice_adapter.py` | An HTTP API for a phone or laptop remote (docs/voice-api.md). |
| `pi/strategist/` | The agent's instructions and MCP config. |
| `pi/sim/` | The fake ESP32 and the simulated world and camera. |
| `pi/tools/` | Session scripts, checkers, the joystick page, `robotctl.py`, `run_tests.py`. |
| `pi/config/` | Every Pi-side setting (YAML). `docs/parameters.md` lists every tunable and how a change takes effect. |
| `pi/fixtures/` | The made-up house the tests use. |
| `docs/` | Contracts (protocol, control socket, MCP, world state, house graph, logging), test sheets, measurements, `history.md`. |
| `CLAUDE.md`, `AGENTS.md` | The working rules and project facts given to the coding agents that helped build this. |

Run ids and dates in the docs come from the build log. The times in them are renumbered, and no recorded runs or maps
are included.

## Licence

MIT. See `LICENSE`.
