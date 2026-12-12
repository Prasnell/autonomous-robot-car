# Voice adapter API, v1

The HTTP API on the Pi that the voice remote (Waveshare ESP32-S3) calls. Code: `pi/voice_adapter.py` (FastAPI,
uvicorn, robot venv). Status: new (2026-10-23, stage 14 Pi side), tested with curl against the fake ESP32
(`pi/tools/test_voice_adapter.sh`) and end to end with the strategist and a simulated car
(`pi/tools/test_strategist_e2e.sh`). The remote's firmware is being built on the Mac; what it does is under "The
remote" below. `pi/tools/demo_up.sh` starts robotd, this adapter and the strategist in one go.

## How a task flows

1. The remote streams audio to Gemini Live, which turns speech into a text task and sends it: `POST /v1/runs` `{"input": "go and look at the door"}`.
2. The adapter types `[voice run=<id>] <text>` into the tmux session `car`, where the robot's strategist Claude
   Code runs (`pi/strategist`, started by `pi/tools/start_car_session.sh`). Never into a development session.
3. The strategist does the task with the robot MCP tools and closes it with
   `complete_run(run_id, status, output)`. The MCP server posts that to `/v1/runs/<id>/complete`.
4. The remote polls `GET /v1/runs/<id>` until the status is no longer `running`; Gemini reads `output` out on the
   remote.
5. Any time: `POST /stop` stops the car first, then the runs, then the strategist's turn. On the remote this is a
   long press of the GPIO 18 button, which calls it directly, bypassing Gemini and Claude.

## Common rules

- Base URL `http://<Pi fixed IP>:8080` for the remote (the router gives the Pi a fixed IP; the remote does not use
  `<pi-hostname>.local`). `http://<pi-hostname>.local:8080` works from a laptop. Listens on 0.0.0.0:8080. `pi/tools/calibrate_lens.py` also uses 8080 for
  its live view; do not run both at once.
- Every endpoint needs `Authorization: Bearer <token>`. The token is in `~/robot_state/voice_token` on the Pi (made
  on the first start, mode 0600, never committed). Wrong or missing: 401.
- `CF-Access-Client-Id` and `CF-Access-Client-Secret` headers are accepted and ignored on every endpoint (the
  remote's firmware always sends them). They never replace the Bearer token and are never logged.
- Request bodies: `Content-Type: application/json`, a `Content-Length` (chunked is refused: 411), at most 65536
  bytes (413), a JSON object (400 otherwise). `POST /stop` is exempt: it needs only the token.
- Run IDs (path and `Idempotency-Key`): 1 to 128 characters of letters, digits, `_` and `-`. Otherwise 400.
- Errors: `{"error": {"code": "<code>", "message": "<text>"}}`.

## Endpoints

| Method and path | Request | Answers |
|---|---|---|
| `GET /v1/models` | | 200 `{"object": "list", "data": [{"id": "car", "object": "model", "owned_by": "llm-robot-car"}]}` while the tmux session `car` exists; 503 `strategist_down` otherwise |
| `POST /v1/runs` | `{"input": "<text>"}` (up to 4000 characters; newlines and control characters become spaces), optional header `Idempotency-Key` | 202 with the run and `Location: /v1/runs/<id>`. The same key with the same input again: 202, the same run, header `Idempotent-Replayed: true`, nothing typed again. The same key with another input: 409 `idempotency_conflict`. No strategist session: 503 `strategist_down` (no run made). Typing failed: 503 `send_failed` (run recorded as failed) |
| `GET /v1/runs/{id}` | | 200 the run; 404 `unknown_run` |
| `POST /stop` | none | sends STOP to robotd at once (control socket), marks every running run `interrupted`, sends Escape to the strategist session. 200 `{"stopped": true, "robotd": {...}, "interrupted": [ids], "strategist_interrupted": true}`; 502 with `"stopped": false` when robotd did not acknowledge (robotd down: `robotd.error` is `robotd_down`). Runs are interrupted either way |
| `POST /v1/activity` | (Bearer token, like every endpoint: the adapter listens on 0.0.0.0, so localhost is not trusted) `{"tool": "<a tool of the activity table>", "phase": "start" or "end", "outcome": {ok, error, why, kind, arrived, complete}}` (outcome on end only) | used by the MCP server, not by the remote (Status labels below). Applies to every running run: 200 `{"runs": [ids]}`. A tool outside the table, an unknown field (a label, say) or an end without an outcome: 400 |
| `POST /v1/runs/{id}/complete` | `{"status": "completed" or "failed", "output": "<up to 4000 characters>"}` | used by the MCP tool `complete_run`, not by the remote. 200 the run; 404 unknown; 409 `not_running` if it is already completed, failed (timeouts included) or interrupted (nothing changes) |

A run:

```
{"run_id": "run_6caf13b61ef36d90", "status": "running", "input": "what can you see?",
 "created": "2026-10-23T21:48:35-07:00", "updated": "2026-10-23T21:48:35-07:00", "output": null, "error": null,
 "reason": null, "why": null, "activity": {"actor": "car", "label": "LOOKING"}, "result": null}
```

### Status labels (2026-12-01)

Two optional fields for the remote's screen, a short label under a status shape. Every other field and endpoint is
as before. Every label lives in one table, `pi/robot/runlabels.py`: uppercase, at most 12 characters, only letters,
digits, space, apostrophe and hyphen (`pi/test_run_labels.py` checks each). The model never writes a label and
nothing here depends on which LLM runs the strategist.

- `activity`: `{"actor": "car" | "arm" | "robot", "label": "<LABEL>"}` while `status` is `running`, else `null`.
  The MCP server posts each activity-table tool's start and end to `POST /v1/activity` (a tool name and a few result
  fields, never a label). A tool running shows its row; between tools, and before the first, it is
  `{"actor": "robot", "label": "THINKING"}`.
- `result`: `{"label": "<LABEL>", "reason": "<code or null>"}` once `status` is `completed`, `failed` or
  `interrupted`, else `null`. Runs saved before 2026-12-01 get DONE, CAN'T DO IT / `other` or STOPPED / `user_stop`
  from their status.

Activity table (tool: actor, label while it runs, label when it was the run's last move and ended well):

| Tool | Actor | Running | Completed |
|---|---|---|---|
| `go_to_landmark`, `follow_path` | car | DRIVING | ARRIVED |
| `drive`, `turn`, `arc` (the person's direct moves) | car | DRIVING | DONE |
| `go_home` | car | GOING HOME | HOME |
| `scan_360` | car | SEARCHING | DONE |
| `find_ball` | car | robotd's phase: DRIVING, SEARCHING, DOCKING | FOUND IT |
| `capture_image` | car | LOOKING | (not a move) |
| `approach_object`, `dock` | car | DOCKING | FOUND IT |
| `scan_scene` (arm, 3.0) | arm | SCANNING | DONE |
| `pick` | arm | PICKING UP | GOT IT |
| `place` | arm | PUTTING AWAY | PUT AWAY |
| `handover` | arm | HANDING OVER | HANDED OVER |
| `stow` | arm | TUCKING | DONE |
| `get_status`, `get_world_state`, `list_landmarks`, `stop`, `speak`, `complete_run` | robot | THINKING | |

find_ball's phase comes from robotd's op `activity` (docs/control.md), which the adapter asks at most every
`ROBOTD_POLL_S`.

Result:

- `completed`: the run's last move (capture_image is not one) ended well: its label, `reason` null. It did not end
  well: that move's failure reason and label, as for a failed run (2026-12-01, so the remote shows Blocked or
  Stopped rather than Done). No move: DONE, `reason` null.
- `failed`: the last move, if it did not end well, gives the code; otherwise the newest activity-table tool that did
  not end well (its refusal's error, its `why`, or a
  drive / turn / arc EVT kind) and the code the reason: `path_blocked` PATH BLOCKED (tier0, obstacle, blocked,
  dead_end, back_limit, pivot_blocked, path_blocked, not_safe_to_move); `not_found` NOT FOUND (not_found,
  no_target_in_view, unknown_landmark, no_tag_found: moved by hand and no tag found looking round,
  face_tag_not_seen: a landmark face's tag not seen at V); `cant_reach` CAN'T REACH (no_progress, viewpoint_error, bearing_error, no_face,
  stall, stuck, too_far, bad_path); `missed` MISSED IT (dock_gap_outside_target); `lost` LOST (lost, tag_lost,
  lost_route, off_path); `dropped` DROPPED IT (arm, 3.0); `safety_stop` SAFETY STOP (motion_latched: robotd
  refused because motion is latched off, esp32_silent, watchdog, failsafe, ESP32 reset or serial lost; latched: a
  behaviour ended by one; 2026-12-06, PATH BLOCKED before); anything else `other` CAN'T DO IT (timeout, esp32_timeout,
  link_error, shutdown, rejected, no_tof, not_level, stopped, cancelled, bad_args, busy, wrong_mode,
  not_available, teleop_active, robotd down, the 10-minute timeout, no failing tool).
- `interrupted`: `POST /stop` is `user_stop` STOPPED.
- Safety stop, `safety_stop` SAFETY STOP (decided 2026-12-01): when the run's last move itself failed because of
  Tier 0 (`why` tier0, or EVT kind TIER0, and not a success), the result is SAFETY STOP whatever status the strategist
  closed it with; `status` stays as sent. A move that met Tier 0 but returned success (`arrived` true, a dock or
  approach ending on it within range) is a success: FOUND IT, not a safety stop. Ending well: `arrived` true when the
  result has it, else EVT kind DONE (drive / turn / arc), else `why` arrived, too_close, done or docked.
  When robotd latches motion off during a run (watchdog, ESP32 reset, serial lost; not latched when the run started),
  the next poll makes the run `interrupted` with `reason` `error`, `why` `latched` and result SAFETY STOP (the
  strategist's later complete_run gets 409; its turn is not interrupted).

Polling (2026-12-01): the remote polls `GET /v1/runs/<id>` once a second while a run runs. No rate limit. A poll
writes a `voice_adapter.log` line only when what it shows changes (status or label), so a two-minute go_home is a
handful of lines, not 120. A poll holds the runs lock only to read the run; robotd is asked outside the lock, at most
once per `ROBOTD_POLL_S`, on its own connection (so `/stop` never waits behind it), for at most
`ROBOTD_POLL_TIMEOUT_S`, and a poll arriving while another is asking gets the last reading at once.

`reason` (added 2026-10-25, demo2; for the remote's eyes): why the run's movement ended, machine-readable, set when
the run leaves `running`. One of `arrived`, `tier0`, `stall`, `tag_lost`, `stopped`, `timeout`, `no_target`, `error`,
or `null` for a run that did not move (a question, a look, a refused move) and while it runs.

From 2026-10-26 the remote sends anything doubtful to the car, so a run may be a general question (answered from
knowledge, no motion), a request for live information the car cannot look up (it says so), or an unclear car
request, completed with one short clarifying question as `output`; the next run is taken as the answer. All three
are `completed` with `reason` `null`. How `reason` is decided:

- `interrupted` (POST /stop) is always `stopped`; the 10-minute timeout is always `timeout`; a mid-run latch (Status
  labels) is `error`.
- Otherwise from the planner records the MCP server wrote into robotd's run folder (`planner.jsonl`, docs/logging.md)
  since the run was created: the outcome of the last accepted call of a tool that moves the car (`go_home`,
  `go_to_landmark`, `follow_path`, `turn`, `arc`, `drive`). Its `why`: `arrived` and `too_close` are `arrived`;
  `tier0`, `obstacle` (follow_path's watch) and `blocked` (something in front of the home box) are `tier0`
  (something in the way); `stall`, `tag_lost` and `stopped` as named; `timeout` and `esp32_timeout` are `timeout`;
  anything else (`no_face`, `off_path`, `latched`, `link_error`, ...) is `error`. A `turn` / `arc` / `drive` result's
  `kind`: `DONE` is `arrived`, `TIER0` `tier0`, `STALL` `stall`, `TIMEOUT` `timeout`, `CANCELLED` `stopped`.
  Both are read from the record's structured `result.outcome`, written from the whole result (2026-12-02; older
  records: by parsing `result.detail`, which is cut to 2000 characters). A move whose result cannot be read either
  way gives `reason` `null` and `why` `unreadable_result`, never `error`, and a `reason_unreadable` line in the
  adapter log: nothing says the move failed (before 2026-12-02 it gave `error`, and the remote's Gemini called two
  arrived runs a failure).
- No accepted move: the newest refused one decides: `no_target_in_view` is `no_target`; `not_safe_to_move`,
  `wrong_mode`, `link_error`, `rejected`, robotd down are `error`; other refusals (`bad_args`, `path_blocked`,
  `busy`) moved nothing: `null`.
- robotd not reachable when the run completes: `null` unless the first rule applies.

`why` (added 2026-10-27): the raw cause behind `reason`, for logs and for people, since `reason` folds several causes
together (`obstacle` and `blocked` are both `tier0`, `off_path` and `no_face` both `error`). The remote reads only
`reason`; `reason` is decided exactly as above. `why` is set at the same moment and is:

- the deciding move's own `why` as robotd gave it: `arrived`, `too_close`, `tier0`, `obstacle`, `blocked`, `off_path`,
  `no_face`, `tag_lost`, `stall`, `stopped`, `esp32_timeout`, `timeout`, `latched`, `link_error`, ...
- for `turn` / `arc` / `drive`, the EVT kind in lower case: `done`, `tier0`, `stall`, `timeout`, `cancelled`
- for a refusal, its error code: `no_target_in_view`, `not_safe_to_move`, ...; also when the refusal moved nothing and
  `reason` is `null` (`bad_args`, `path_blocked`, `busy`)
- `stopped` for an interrupted run, `run_timeout` for the adapter's 10-minute timeout, `unreadable_result` when the
  result could not be read (`reason` `null`)
- `null` when `reason` is `null` and nothing was refused, while the run runs, and on runs saved before 2026-10-27

The adapter log's `complete` line carries both: `event=complete run_id=... status=completed reason=tier0 why=obstacle`.

`status`: `running`, `completed`, `failed`, `interrupted` (POST /stop, or robotd latched mid-run: Status labels). A run not completed within 10 minutes
becomes `failed` with `"error": "Timed out after 10 minutes"` (decided 2026-10-23, so the remote's final-status
list covers it; older run files with a `timed_out` status read the same way). Runs live in `~/robot_state/voice_runs.json` (schema
`voice-runs/1`, the newest 500), so restarting the adapter keeps them. Each request is a line in `~/robot_state/voice_adapter.log` (never the token), except a `GET /v1/runs/<id>` poll that shows nothing new.

## The remote

Waveshare ESP32-S3-Touch-AMOLED-2.16, running a port of a Gemini Live firmware. Built later in a separate repo on
the Mac; nothing here depends on it. What it does, and how the adapter fits:

| Remote behavior | Adapter side |
|---|---|
| Audio goes to Gemini Live, which calls the adapter with text | Text only (`input`); no speech-to-text on the Pi |
| Gemini speaks the answer on the remote | `output` is written for speaking (the strategist's CLAUDE.md asks for one to three short sentences, no markdown). Robot-local events (Tier 0, watchdog, modes) stay on the Pi's Piper speaker |
| One pending task at a time | The adapter accepts several running runs; the remote simply never sends a second one |
| Polls `GET /v1/runs/<id>` once a second (every 5 s before 2026-12-01) | No rate limit; a poll is cheap and logged only when it shows something new (Status labels) |
| Truncates `output` to 6000 characters | `output` is at most 4000, so never truncated |
| Final: `completed`, `failed`, `cancelled`, `interrupted` | The adapter never sends `cancelled`. Every final status it sends is in this list, timeouts included (`failed`) |
| Notifies on `waiting_for_approval` | The adapter never sends it: the strategist session allows the robot tools and denies everything else, so it never stops to ask |
| Checks its token at boot with a GET | Use `GET /v1/models` (or `GET /v1/runs/<any id>`). Only 401 means a bad token. 200 is all well; 503 `strategist_down` means the token was accepted but the strategist session is down; 404 `unknown_run` from `/v1/runs/<id>` also means the token was accepted (all tested) |
| Long press on GPIO 18: `POST /stop` directly | `/stop` needs only the token: no body, no Content-Type, with or without `Content-Length: 0`, and answers within 500 ms (tested). The car stops first, then the running runs become `interrupted` and stay so (a late `complete_run` gets 409), then the strategist's turn is interrupted; the next task works normally (tested end to end mid go_home, 2026-10-25) |
| HTTPS with a pinned root certificate, CF-Access headers, Bearer token | Plain HTTP today. CF headers ignored (tested). See open items |

Confirmed: the firmware sends an `Idempotency-Key` with every submission and reuses it on retries, so a retried
POST gets the same run back (`Idempotent-Replayed: true`) and the task is never typed twice. The key must be 1 to
128 letters, digits, `_` or `-` (a UUID is fine, tested); anything else is 400 `bad_idempotency_key`.

Checked against the adapter on 2026-10-25 for the four things the firmware does: the boot token check, submitting
with an Idempotency-Key, polling every 5 s, and the long-press `POST /stop` with only the Bearer header. No adapter
change was needed.

go_home and the car's own speaker (2026-10-25): at the start of `go_home` the car says "Heading home." and nothing
more about that behavior (no docking or finish lines), so the remote's reading of the result never overlaps it.
Safety phrases (obstacle, faults) are always said.

### Open items

1. **Transport.** The remote talks HTTPS only and verifies the server against a pinned root certificate; the
   adapter is plain HTTP. Planned fix: local HTTPS with Prasad's own certificate authority (the CA's root pinned on
   the remote, a server certificate for the Pi's fixed IP, uvicorn started with `--ssl-certfile` and
   `--ssl-keyfile`). Not done; until then the remote cannot reach the adapter.

## Example

```
TOKEN=$(cat ~/robot_state/voice_token)
curl -s -H "Authorization: Bearer $TOKEN" http://<pi-hostname>.local:8080/v1/models
curl -s -H "Authorization: Bearer $TOKEN" -H "Content-Type: application/json" -H "Idempotency-Key: btn-0001" \
     -d '{"input": "what can you see?"}' http://<pi-hostname>.local:8080/v1/runs
curl -s -H "Authorization: Bearer $TOKEN" http://<pi-hostname>.local:8080/v1/runs/run_6caf13b61ef36d90
curl -s -X POST -H "Authorization: Bearer $TOKEN" http://<pi-hostname>.local:8080/stop
```

Watching a run's labels once a second (prints status, activity and result until the run ends):

```
RUN=$(curl -s -H "Authorization: Bearer $TOKEN" -H "Content-Type: application/json" \
      -d '{"input": "go home"}' http://<pi-hostname>.local:8080/v1/runs | python3 -c 'import json,sys; print(json.load(sys.stdin)["run_id"])')
while :; do
  curl -s -H "Authorization: Bearer $TOKEN" http://<pi-hostname>.local:8080/v1/runs/$RUN | python3 -c '
import json, sys, time; r = json.load(sys.stdin)
print(time.strftime("%H:%M:%S"), r["status"], json.dumps(r["activity"]), json.dumps(r["result"]))
sys.exit(r["status"] != "running")' || break
  sleep 1
done
```
