# Robot MCP server, v1

The only way a model reaches the robot stack (CLAUDE.md: nothing else in `pi/` may depend on Claude). Code:
`pi/mcp_server.py`, run over stdio by the strategist's Claude Code session in the robot venv. It never opens the
serial port: every tool is an op on robotd's control socket (docs/control.md), so robotd must be running.

Status: new (2026-10-23, stage 11 against the fake ESP32). demo2 (2026-10-25): `capture_image`, `turn` as a real
tool, `arc`, speed cap 275 mm/s (presets creep and slow only; go_to_tag's default cap). 2026-10-24: `go_to_landmark` (tag landmarks) and
`go_home` drive, through robotd's go_to_tag behavior (demo slice of stage 09). The other goal tools wait for stage 09.

## Tools

Every tool returns `{"ok": true, "result": {...}}` or `{"ok": false, "error": "<code>", "detail": "<text>"}`
(docs/world-state.md). An error never moves the car.

| Tool | Args | Does |
|---|---|---|
| `get_status` | | robotd `status`: mode, pose (home-tag frame, with `src`, and `heading` anchored or unknown with a `heading_note`), ToF, wheel speeds, latched, mission |
| `get_world_state` | | the world-state/2 text |
| `list_landmarks` | | navigable house-graph landmarks with zone, confidence and id, then the map.json landmarks (home L1, tag landmarks) |
| `capture_image` | | the newest camera frame (640x360 JPEG, taken at least 300 ms after the last move ended) as an image block, after a text block `{"ok": true, "result": {annotation, tags, tof, pose, t_pi, age_ms, stale, settled, width, height}}`. `annotation` is a short plain-text note: tags in view with distance and bearing, the ToF's left / centre / right, the pose. Never moves the car. Needs robotd `--camera` (demo2, 2026-10-25) |
| `stop` | | `STOP` at once. Always allowed |
| `speak` | `text` (up to 200 characters) | said through robotd's voice |
| `drive` | `mm` (-150 to 1000), `preset` (creep or slow; default slow) | debug: `DRIVE`, waits for the end, returns `kind`, `dist`, `deg`. Refused within 250 mm of something ahead |
| `turn` | `deg` (-360 to 360, positive left; 360 is a spin in place), `preset` (creep or slow) | one `TURN` in place, the person's direct requests only (never navigation). Refused unless the ToF reads at least 160 mm ahead |
| `arc` | `radius_mm` (300 to 5000), `deg` (-360 to 360, positive left; 360 is a circle), `preset` (creep or slow) | one forward `ARC`, direct requests only. Refused unless the ToF minimum is over the arc's forward sweep + 50 mm setback + 100 mm (the detail and `clear_needed_mm` give the number), or when it would run over 17 s (the ESP32's 20 s command limit) |
| `follow_path` | `waypoints` (1 to 5 `[x_mm, y_mm]`, the front centre), `frame` (`home` or `car`) | one smooth curve on streamed VEL, for getting around obstacles; blocks like `go_home`; `stop` goes through. Results and refusals: docs/control.md, follow_path |
| `go_to_landmark` | `landmark_id` (id or name), optional `viewpoint_mm`, legacy `standoff_mm` | follow the house trail to a viewpoint and stop facing the selected landmark. Zone qualification resolves names; otherwise nearest wins. Requires an anchored pose. Returns selected landmark, viewpoint, legs, odometry distance, end pose, bearing error and elapsed time. Tag targets retain their old behavior. See docs/control.md, Semantic go_to_landmark |
| `go_home` | | continuous go-home (reworked 2026-11-01 evening, `robot/gohome.py`, tuning `pi/config/go_home.yaml`): streamed VEL toward the home tag with the heading held on the gyro, speed by distance (up to `open_preset`, med, capped by robotd `--max-speed`), one pivot (TURN) per change of direction, the side kept round each obstacle, one back-up per obstacle (again once `back_again_mm` has been driven since), then go_to_tag's DOCK final 75 mm from it, handed over while moving. Home not in view at the start: pivots in `find_step_deg` steps looking for it (`no_target_in_view` after `find_max_deg`). No path, no map, no heading anchor. Up to `timeout_s` (180) plus the dock; the MCP waits 330 s. `why`: arrived, dead_end, no_progress, no_target_in_view, tag_lost, blocked, tier0, timeout, stopped, link_error, no_tof; `route` counts pivots, searches, backups, edge_follows, tier0, turn_caps, find_deg, driven_mm, max_v, obstacles |
| `scan_360` | | (2026-10-31, Demo 3) one slow pivot of 360 by the gyro, VEL at creep, YOLO on every frame; blocks until the car stops (about 10 s). Returns `complete`, `why` (done, tier0, stall, stuck, timeout, stopped, ...), `turned_deg`, `heading_src`, `frames`, `objects` best first (`label`, `conf`, `frames`, `bearing_deg` home frame, `rel_bearing_deg`, `dist_from_car_mm`, `gap_mm`, `dist_src` tof or ground, `x_mm`, `y_mm`) and `contact_sheet` (a JPEG path in the run's scans/). Needs robotd `--camera --yolo`, else `not_available`; ToF 160 mm clear ahead, else `not_safe_to_move` |
| `find_ball` | `landmark` | Go to a mapped landmark, look for a sports ball, dock, and celebrate. |
| `approach_object` | `label` (a COCO class: orange, apple, banana, sports ball, ...; plurals and articles are fine, other words `bad_args`) | (2026-10-31, Demo 3) the object in view, else the last scan's: a gyro TURN to it when more than 20 deg off, VEL on the YOLO box's bearing with the go_to_tag speed ramp to a 350 mm gap, a still re-measure, a creep TURN to centre, then DOCK ON + UNTIL 125 creep for the rest on the encoders, to a 75 mm stand-off; Tier 0 on throughout. Blocks until the car stops. Returns `arrived`, `why` (arrived, not_found, lost, blocked, stall, esp32_timeout, timeout, stopped, ...), `gap_mm`, `gap_src`, `offset_mm`, `found_in` (view or scan), `measured`, `phases`, `detail`. Needs `--camera --yolo` |
| `dock(target)` | | `not_available` until stage 09 |
| `complete_run` | `run_id`, `status` (completed or failed), `output` (up to 4000 characters) | closes a voice task (docs/voice-api.md) |

`go_to_landmark`, `go_home` and `follow_path` run in a worker thread on a second connection to robotd, so the event loop stays
free: a `stop` call made while they run goes out at once, and they return `why: stopped`. Both need robotd started
with `--camera`; without it they answer `not_available`.

Arguments of the wrong type (text for `mm`, a missing `mm`) are refused by the MCP layer before the tool runs;
the model sees a validation error. Everything else is checked by robotd and comes back as `bad_args` with the
reason. Error codes: docs/control.md, plus `unknown_run` and `adapter_error` from `complete_run`. While the phone joystick drives, every
motion tool returns `teleop_active` (docs/control.md, teleop).

## Status labels

Each call of a tool in the activity table (`pi/robot/runlabels.py`: the motion tools, `capture_image`, the arm tools
to come) posts its start and its end to the voice adapter's `POST /v1/activity` (docs/voice-api.md, Status labels):
the tool's name and, at the end, `ok`, `error`, `why`, `kind`, `arrived`, `complete` from its result. Never a label,
never the model's text. Each post waits at most `ACTIVITY_POST_S` and never fails the tool (the adapter may be down).
Other tools post nothing: the remote shows THINKING.

## Planner record

Every tool call that reaches the server is one `planner/1` line in the robotd run's `planner.jsonl`
(docs/logging.md), or in `~/robot_state/planner_robotd_down.jsonl` when robotd is not running. Fields this server
can know: the tool call and its arguments, `validation.accepted` (false for every error: planner mistakes),
the result, `timing.execution_ms`, the pose and nav state after, the mission, `inputs.images` (the JPEG path of a
`capture_image`), and `inputs.world_state`: the newest
get_world_state text this server returned to the model (null before the first one). The model's own text is not
visible to an MCP server, so `response.text` is null. `model.name` comes from `ROBOT_MODEL_NAME` in the server's
environment (set in `pi/strategist/.mcp.json`).

## Running it

- The strategist session's `pi/strategist/.mcp.json` starts it; nothing to run by hand.
- `robot` is the only MCP server that session loads. `pi/strategist/.claude/settings.json` sets
  `disableClaudeAiConnectors`, approves only `robot` from `.mcp.json`, and disables the synced `github` plugin.
  This applies to that folder only. Check: `cd pi/strategist && claude mcp list` shows only `robot`.
- Test: `~/venvs/robot/bin/python pi/test_mcp.py` (fake ESP32, robotd and the server over stdio, about 40 s).
  The driving goal tools: `~/venvs/robot/bin/python pi/test_go_to_tag.py --only mcp`.

Stage 7 uses the current published house graph for semantic navigation. Ask list_landmarks for
available targets; use an id or a name such as `couch in the family area`. `viewpoint_mm` overrides
the viewing range in navigation.yaml; it is the camera lens's range to the landmark. When the trail
cannot get that close the result's viewpoint has `beyond_requested: true` and the actual
`landmark_distance_mm`; say so. The car ends stopped facing the target, without scanning
or approaching it. Say which ambiguous landmark was selected from the result. Low-confidence
locations navigate to their zone place. An inferred zone is explicitly marked `nearest_place`.
The semantic goal connection waits for navigation.yaml timeout_s plus reply allowance.


### Find the ball by a landmark

Call `find_ball(landmark="island")` for "find the ball by the island". This goal
uses the blocking goal connection, leaving `stop` available. Read `why` before
announcing success: `found` reports detection and `docked` reports an in-range
dock. On `not_found` or `lost`, report what `looks` checked. The result also
reports pivot travel, search creep, dock gap, elapsed time, celebration and
whether robotd wrote the house-graph sighting. See [control.md](control.md#find-a-ball-by-a-landmark-stage-8).
