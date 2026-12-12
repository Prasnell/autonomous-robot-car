#!/bin/bash
# Curl test for the voice adapter (pi/voice_adapter.py, docs/voice-api.md). No hardware, no real strategist.
#
# Starts the fake ESP32, robotd (temporary state folder and HOME), a tmux session on its own tmux server whose pane
# runs `cat` so every typed line lands in a file, and the adapter on 127.0.0.1:18080. Then checks each endpoint
# with curl: the token, the CF-Access headers (accepted, ignored, never logged), /v1/models with and without the
# session, runs and Idempotency-Key, the body rules (Content-Length, 64 KB, JSON), run IDs, completing a run (curl,
# then the MCP tool complete_run over stdio), /stop (STOP reaches the ESP32, runs interrupted, Escape sent), /stop
# with robotd down, and the run timeout (a second adapter with a 2 s timeout: failed, "Timed out after 10 minutes").
#
# Usage: pi/tools/test_voice_adapter.sh            (about 30 s; TMUX_BIN=/path/to/tmux if tmux is not on PATH)

set -u
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
PY="$HOME/venvs/robot/bin/python"
TMUX_BIN="${TMUX_BIN:-tmux}"
PORT=18080
URL="http://127.0.0.1:$PORT"
T="$(mktemp -d)"
SOCK="cartest_$$"
PIDS=()
FAILS=0

cleanup() {
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    "$TMUX_BIN" -L "$SOCK" kill-server 2>/dev/null
    wait 2>/dev/null
    rm -rf "$T"
}
trap cleanup EXIT

command -v curl >/dev/null || { echo "curl is not installed"; exit 2; }
command -v "$TMUX_BIN" >/dev/null || { echo "tmux not found (sudo apt install tmux, or TMUX_BIN=...)"; exit 2; }
[ -x "$PY" ] || { echo "no robot venv at $PY (see pi/requirements-robot.txt)"; exit 2; }

check() {   # check "label" <condition command...>
    local label="$1"; shift
    if "$@"; then echo "[ok] $label"; else echo "[WRONG] $label (HTTP $CODE: $(head -c 300 "$T/body"))"; FAILS=$((FAILS + 1)); fi
}
req() {     # req METHOD PATH [curl args]: sets CODE, body in $T/body, headers in $T/headers
    local m="$1" p="$2"; shift 2
    CODE=$(curl -s -o "$T/body" -D "$T/headers" -w '%{http_code}' -X "$m" "$URL$p" "$@")
}
auth=(-H "Authorization: Bearer TOKEN_PLACEHOLDER")
jget() { python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); [d:=d[int(k) if isinstance(d, list) else k] for k in sys.argv[2:]]; print(d)' "$T/body" "$@" 2>/dev/null; }
is() { [ "$1" = "$2" ]; }
typed_count() { grep -c -F "$1" "$T/typed.txt" 2>/dev/null || true; }
wait_for() { for _ in $(seq 1 100); do eval "$1" && return 0; sleep 0.1; done; return 1; }

# ---------------- start everything ----------------
python3 "$REPO/pi/sim/fake_esp32.py" --link "$T/esp" > "$T/fake.out" 2>&1 & PIDS+=($!)
wait_for "[ -e '$T/esp' ]" || { echo "fake ESP32 did not start"; exit 2; }
mkdir -p "$T/frames"         # a few plain JPEGs as the camera (FolderTagSource), so --film has frames to save
python3 -c 'import sys, cv2, numpy as np
for i in range(5): cv2.imwrite(f"{sys.argv[1]}/{i:03d}.jpg", np.full((360, 640, 3), 40 * i, np.uint8))' "$T/frames"
HOME="$T" python3 "$REPO/pi/robotd.py" --port "$T/esp" --state-dir "$T/state" --voice off --tag t14 \
    --camera "$T/frames" --film > "$T/robotd.out" 2>&1 & RD=$!; PIDS+=($RD)
wait_for "[ -S '$T/state/robotd.sock' ]" || { echo "robotd did not start"; cat "$T/robotd.out"; exit 2; }
"$TMUX_BIN" -L "$SOCK" new-session -d -s cartest -x 200 -y 50 "cat > '$T/typed.txt'"
"$PY" "$REPO/pi/voice_adapter.py" --host 127.0.0.1 --port $PORT --state-dir "$T/state" --session cartest \
    --tmux "$TMUX_BIN" --tmux-socket "$SOCK" > "$T/adapter.out" 2>&1 & PIDS+=($!)
wait_for "curl -s -o /dev/null $URL/v1/models" || { echo "adapter did not start"; cat "$T/adapter.out"; exit 2; }
TOKEN="$(cat "$T/state/voice_token")"
auth=(-H "Authorization: Bearer $TOKEN")
J=(-H "Content-Type: application/json")
echo "fake ESP32, robotd, tmux session cartest and the adapter are up ($T)"

# ---------------- token ----------------
for e in "GET /v1/models" "POST /v1/runs" "GET /v1/runs/run_x" "POST /v1/runs/run_x/complete" "POST /stop"; do
    set -- $e
    req "$1" "$2" "${J[@]}" -d '{}'
    c1=$CODE
    req "$1" "$2" "${J[@]}" -d '{}' -H "Authorization: Bearer wrong-token-0123456789"
    check "token: $e without a token and with a wrong one is 401" is "$c1/$CODE" "401/401"
done
check "token file is mode 600" is "$(stat -c %a "$T/state/voice_token")" "600"

# ---------------- Cloudflare Access headers ----------------
# The remote's firmware always sends these with the Bearer token. They are accepted and ignored, never logged,
# and never stand in for the token.
CF_SECRET="cf-secret-$$-do-not-log"
cf=(-H "CF-Access-Client-Id: cf-id-test.access" -H "CF-Access-Client-Secret: $CF_SECRET")
req GET /v1/models "${auth[@]}" "${cf[@]}"
check "cf headers: GET /v1/models with them is 200" is "$CODE" "200"
req POST /v1/runs "${auth[@]}" "${cf[@]}" "${J[@]}" -d '{"input": "cf header check"}'
RCF="$(jget run_id)"
check "cf headers: POST /v1/runs with them is 202" is "$CODE/$(jget status)" "202/running"
req GET "/v1/runs/$RCF" "${auth[@]}" "${cf[@]}"
check "cf headers: GET /v1/runs/{id} with them is 200" is "$CODE/$(jget run_id)" "200/$RCF"
req GET /v1/models "${cf[@]}"
check "cf headers: they do not replace the token (401 without it)" is "$CODE" "401"

# ---------------- models ----------------
req GET /v1/models "${auth[@]}"
check "models: 200 while the strategist session exists" is "$CODE/$(jget data 0 id)" "200/cartest"
"$TMUX_BIN" -L "$SOCK" rename-session -t cartest cartest_away
req GET /v1/models "${auth[@]}"
check "models: 503 strategist_down without it" is "$CODE/$(jget error code)" "503/strategist_down"
# The remote checks its token at boot with a GET: only 401 means a bad token; 503 (no strategist) and 404 do not
req GET /v1/runs/boot_check "${auth[@]}"
check "boot check: GET /v1/runs/<unknown> with the token is 404, not 401" is "$CODE/$(jget error code)" "404/unknown_run"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"input": "anyone there"}'
check "runs: 503 without the session, nothing created" is "$CODE/$(jget error code)" "503/strategist_down"
"$TMUX_BIN" -L "$SOCK" rename-session -t cartest_away cartest

# ---------------- runs ----------------
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Idempotency-Key: key-001" -d '{"input": "what can you see?"}'
RID="$(jget run_id)"
check "runs: 202 with a run_id, status running" is "$CODE/$(jget status)" "202/running"
check "runs: Location header" grep -qi "^location: /v1/runs/$RID" "$T/headers"
wait_for "[ \"\$(typed_count '[voice run=$RID] what can you see?')\" = 1 ]"
check "runs: the strategist session got \"[voice run=$RID] what can you see?\"" \
    is "$(typed_count "[voice run=$RID] what can you see?")" "1"
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Idempotency-Key: key-001" -d '{"input": "what can you see?"}'
check "runs: same Idempotency-Key and input: 202, same run, replayed" is "$CODE/$(jget run_id)" "202/$RID"
check "runs: replay header" grep -qi "^idempotent-replayed: true" "$T/headers"
sleep 0.5
check "runs: the replay was not typed again" is "$(typed_count "[voice run=$RID]")" "1"
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Idempotency-Key: key-001" -d '{"input": "something else"}'
check "runs: same key, different input: 409" is "$CODE/$(jget error code)" "409/idempotency_conflict"
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Idempotency-Key: bad key!" -d '{"input": "x"}'
check "runs: an Idempotency-Key with a space and ! is 400" is "$CODE/$(jget error code)" "400/bad_idempotency_key"
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Idempotency-Key: 3f2b8c1e-9a4d-4c2e-8b1f-0d6e5a7c9b21" -d '{"input": "uuid key"}'   # gitleaks:allow (a made-up UUID, not a secret)
check "runs: a UUID Idempotency-Key is accepted" is "$CODE/$(jget status)" "202/running"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d $'{"input": "two\\nlines\\u0007 and a bell"}'
R2="$(jget run_id)"
wait_for "[ \"\$(typed_count '[voice run=$R2] two lines and a bell')\" = 1 ]"
check "runs: newlines and control characters become spaces (one typed line)" \
    is "$CODE/$(typed_count "[voice run=$R2] two lines and a bell")" "202/1"

# ---------------- body rules ----------------
req POST /v1/runs "${auth[@]}" -H "Content-Type: text/plain" -d 'hello'
check "body: text/plain is 415" is "$CODE" "415"
req POST /v1/runs "${auth[@]}" "${J[@]}" -H "Transfer-Encoding: chunked" -d '{"input": "x"}'
check "body: chunked (no Content-Length) is 411" is "$CODE/$(jget error code)" "411/length_required"
python3 -c 'import json; print(json.dumps({"input": "x" * 70000}))' > "$T/big.json"
req POST /v1/runs "${auth[@]}" "${J[@]}" --data-binary @"$T/big.json"
check "body: 70 KB is 413" is "$CODE/$(jget error code)" "413/too_large"
python3 -c 'import json; print(json.dumps({"input": "x" * 5000}))' > "$T/long.json"
req POST /v1/runs "${auth[@]}" "${J[@]}" --data-binary @"$T/long.json"
check "body: input over 4000 characters is 400" is "$CODE/$(jget error code)" "400/bad_body"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"input": '
check "body: broken JSON is 400" is "$CODE/$(jget error code)" "400/bad_body"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"text": "hi"}'
check "body: a missing input field is 400" is "$CODE/$(jget error code)" "400/bad_body"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"input": "   "}'
check "body: empty input is 400" is "$CODE/$(jget error code)" "400/bad_body"
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '["input"]'
check "body: a JSON array is 400" is "$CODE/$(jget error code)" "400/bad_body"

# ---------------- run IDs ----------------
req GET "/v1/runs/$RID" "${auth[@]}"
check "run: GET shows it running with its input" is "$CODE/$(jget status)/$(jget input)" "200/running/what can you see?"
req GET /v1/runs/bad.id "${auth[@]}"
check "run: an id with a dot is 400" is "$CODE/$(jget error code)" "400/bad_run_id"
req GET "/v1/runs/$(printf 'a%.0s' $(seq 1 129))" "${auth[@]}"
check "run: a 129-character id is 400" is "$CODE/$(jget error code)" "400/bad_run_id"
req GET "/v1/runs/$(printf 'a%.0s' $(seq 1 128))" "${auth[@]}"
check "run: a 128-character id is valid, unknown: 404" is "$CODE/$(jget error code)" "404/unknown_run"

# ---------------- completing ----------------
req POST "/v1/runs/$RID/complete" "${auth[@]}" "${J[@]}" -d '{"status": "done", "output": "x"}'
check "complete: status done (not completed or failed) is 400" is "$CODE" "400"
req POST "/v1/runs/$RID/complete" "${auth[@]}" "${J[@]}" -d '{"status": "completed", "output": "I can see a chair."}'
check "complete: 200, completed" is "$CODE/$(jget status)" "200/completed"
req GET "/v1/runs/$RID" "${auth[@]}"
check "complete: GET shows the output" is "$(jget status)/$(jget output)" "completed/I can see a chair."
check "reason: a run that did not move has reason null" is "$(jget reason)" "None"
RD_RUN="$(ls -d "$T"/runs/*-t14 | head -1)"
check "film: robotd --film logged film_start and film_end for the run" bash -c \
    "grep -q ' film_start .*run_id=$RID' '$RD_RUN/robotd.log' && grep -q ' film_end .*run_id=$RID' '$RD_RUN/robotd.log'"
check "film: takes.jsonl has the take with frames saved, none dropped, GRIDs asked" python3 -c 'import json, sys
t = [json.loads(l) for l in open(sys.argv[1] + "/takes.jsonl") if json.loads(l)["run_id"] == sys.argv[2]]
sys.exit(not (t and t[0]["frames_saved"] > 0 and t[0]["frames_dropped"] == 0 and t[0]["grids"] > 0
              and t[0]["why"] == "complete"))' "$RD_RUN" "$RID"
check "film: the adapter log has film on and off for the run" bash -c \
    "grep -q 'event=film run_id=$RID on=1' '$T/state/voice_adapter.log' && grep -q 'event=film run_id=$RID on=0' '$T/state/voice_adapter.log'"
check "why: a run that did not move has why null" is "$(jget why)" "None"

# reason from the planner records the MCP server writes into robotd's run folder during the run
RD_RUN="$(ls -d "$T"/runs/*-t14 | head -1)"
plan_rec() {    # plan_rec <tool> <accepted 1|0> <validation reason or ""> <result detail JSON>
    python3 -c 'import json, sys, time
name, acc, why, detail = sys.argv[2:6]
rec = {"schema": "planner/1", "t_wall": time.time(), "response": {"tool_call": {"name": name, "args": {}}},
       "validation": {"accepted": acc == "1", "reason": why or None}, "result": {"detail": detail}}
open(sys.argv[1] + "/planner.jsonl", "a").write(json.dumps(rec) + "\n")' "$RD_RUN" "$@"
}
reason_case() {  # reason_case <label> <want> <want why> <plan_rec args>...; one run, its records, complete, GET
    local label="$1" want="$2" want_why="$3"; shift 3
    req POST /v1/runs "${auth[@]}" "${J[@]}" -d "{\"input\": \"reason test $label\"}"
    local rid; rid="$(jget run_id)"
    while [ $# -ge 4 ]; do plan_rec "$1" "$2" "$3" "$4"; shift 4; done
    req POST "/v1/runs/$rid/complete" "${auth[@]}" "${J[@]}" -d '{"status": "completed", "output": "ok"}'
    req GET "/v1/runs/$rid" "${auth[@]}"
    check "reason: $label -> $want" is "$(jget reason)" "$want"
    check "why: $label -> $want_why" is "$(jget why)" "$want_why"
}
sleep 0.05
reason_case "go_home arrived" arrived arrived go_home 1 "" '{"arrived": true, "why": "arrived"}'
reason_case "follow_path then go_home ended by Tier 0" tier0 tier0 follow_path 1 "" '{"why": "arrived"}' \
    go_home 1 "" '{"arrived": false, "why": "tier0"}'
reason_case "follow_path stopped by the watch (obstacle)" tier0 obstacle follow_path 1 "" '{"why": "obstacle"}'
reason_case "go_home tag lost" tag_lost tag_lost go_home 1 "" '{"why": "tag_lost"}'
reason_case "go_home stall" stall stall go_home 1 "" '{"why": "stall"}'
reason_case "go_home stopped" stopped stopped go_home 1 "" '{"why": "stopped"}'
reason_case "go_home esp32_timeout" timeout esp32_timeout go_home 1 "" '{"why": "esp32_timeout"}'
reason_case "go_home no_face" error no_face go_home 1 "" '{"why": "no_face"}'
reason_case "follow_path off the path" error off_path follow_path 1 "" '{"why": "off_path"}'
reason_case "go_home blocked (something in front of the home box)" tier0 blocked go_home 1 "" '{"why": "blocked"}'
reason_case "go_home refused, tag not in view" no_target no_target_in_view go_home 0 no_target_in_view '"tag 10 is not in view"'
check "why: the adapter log's complete line has why=obstacle" grep -q "event=complete .*reason=tier0 why=obstacle" "$T/state/voice_adapter.log"
reason_case "turn DONE" arrived done turn 1 "" '{"kind": "DONE", "deg": 90}'
reason_case "arc ended by Tier 0" tier0 tier0 arc 1 "" '{"kind": "TIER0"}'
reason_case "only looked (capture_image, get_world_state)" None None capture_image 1 "" '{}' get_world_state 1 "" '{}'
reason_case "a refused follow_path (bad bend) and nothing else" None bad_args follow_path 0 bad_args '"tight"'

# 2026-12-02: long results. The record is built as the MCP server builds it (mcp_server.outcome_record and the
# detail cut to DETAIL_MAX), from the two results whose cut detail made an arrived run read as reason "error".
plan_rec_mcp() {    # plan_rec_mcp <tool> <function of sim/long_results.py>
    "$PY" -c 'import json, sys, time
sys.path.insert(0, sys.argv[1] + "/pi")
import mcp_server
from sim import long_results
res = getattr(long_results, sys.argv[4])()
r = {"ok": True, "result": res}
detail = json.dumps(res)
assert len(detail) > mcp_server.DETAIL_MAX, len(detail)
rec = {"schema": "planner/1", "t_wall": time.time(), "response": {"tool_call": {"name": sys.argv[3], "args": {}}},
       "validation": {"accepted": True, "reason": None},
       "result": {"status": "ok", "outcome": mcp_server.outcome_record(r), "detail": detail[:mcp_server.DETAIL_MAX]}}
open(sys.argv[2] + "/planner.jsonl", "a").write(json.dumps(rec) + "\n")' "$REPO" "$RD_RUN" "$@"
}
long_case() {   # long_case <label> <want> <want why> <tool> <function>
    req POST /v1/runs "${auth[@]}" "${J[@]}" -d "{\"input\": \"reason test $1\"}"
    local rid; rid="$(jget run_id)"
    plan_rec_mcp "$4" "$5"
    req POST "/v1/runs/$rid/complete" "${auth[@]}" "${J[@]}" -d '{"status": "completed", "output": "ok"}'
    req GET "/v1/runs/$rid" "${auth[@]}"
    check "reason: $1 -> $2" is "$(jget reason)" "$2"
    check "why: $1 -> $3" is "$(jget why)" "$3"
}
long_case "go_to_landmark over 2000 characters, 11 legs, one path_blocked then arrived" arrived arrived \
    go_to_landmark go_to_landmark_long
long_case "go_home with the trail back over 2000 characters" arrived arrived go_home go_home_with_trail_long
# a record without outcome whose detail was cut mid-JSON (before 2026-12-02): neutral, never "error", and logged
CUT="$("$PY" -c 'import json, sys; sys.path.insert(0, sys.argv[1] + "/pi")
from sim import long_results; print(json.dumps(long_results.go_home_with_trail_long())[:2000])' "$REPO")"
reason_case "an old record cut mid-JSON (no outcome)" None unreadable_result go_home 1 "" "$CUT"
check "why: the adapter log says the reason was unreadable" grep -q "event=reason_unreadable run_id=$(jget run_id)" \
    "$T/state/voice_adapter.log"
req POST "/v1/runs/$RID/complete" "${auth[@]}" "${J[@]}" -d '{"status": "failed", "output": "again"}'
check "complete: a second complete is 409, nothing changed" is "$CODE/$(jget error code)" "409/not_running"

# the MCP tool, as the strategist would call it
MCP_OUT="$("$PY" - "$REPO" "$T/state" "$URL" "$R2" <<'EOF'
import asyncio, json, sys
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
repo, state, url, rid = sys.argv[1:]
async def main():
    p = StdioServerParameters(command=sys.executable, args=[f"{repo}/pi/mcp_server.py", "--state-dir", state,
                                                             "--adapter", url])
    async with stdio_client(p) as (r, w):
        async with ClientSession(r, w) as s:
            await s.initialize()
            a = await s.call_tool("complete_run", {"run_id": rid, "status": "completed", "output": "Two lines, yes."})
            b = await s.call_tool("complete_run", {"run_id": "run_nosuch", "status": "failed", "output": "x"})
            print(a.content[0].text.replace("\n", " "))
            print(b.content[0].text.replace("\n", " "))
asyncio.run(main())
EOF
)"
echo "$MCP_OUT" | head -1 > "$T/body"
check "complete_run (MCP tool): ok, run completed" is "$(jget ok)/$(jget result status)" "True/completed"
echo "$MCP_OUT" | sed -n 2p > "$T/body"
check "complete_run (MCP tool): an unknown run is unknown_run" is "$(jget error)" "unknown_run"

# ---------------- stop ----------------
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"input": "drive to the door"}'
R3="$(jget run_id)"
STOPS_BEFORE=$(grep -c " TX [0-9]* STOP$" "$T"/runs/*-t14/bridge.log)
T0=$(date +%s%N)
req POST /stop "${auth[@]}"            # no body, no Content-Length: a stop button must still work
MS=$(( ($(date +%s%N) - T0) / 1000000 ))
check "stop: 200, STOP acknowledged by the ESP32 (took $MS ms)" is "$CODE/$(jget stopped)" "200/True"
check "stop: answered within 500 ms" [ "$MS" -lt 500 ]
STOPS_AFTER=$(grep -c " TX [0-9]* STOP$" "$T"/runs/*-t14/bridge.log)
check "stop: one more STOP in robotd's bridge.log" is "$((STOPS_AFTER - STOPS_BEFORE))" "1"
check "stop: the running run is listed as interrupted" grep -q "$R3" "$T/body"
ESC_FLAG="$(jget strategist_interrupted)"
req GET "/v1/runs/$R3" "${auth[@]}"
check "stop: GET shows it interrupted" is "$(jget status)" "interrupted"
check "reason: an interrupted run has reason stopped" is "$(jget reason)" "stopped"
check "why: an interrupted run has why stopped" is "$(jget why)" "stopped"
sleep 0.3
pane_esc() { [ "$ESC_FLAG" = "True" ] && "$TMUX_BIN" -L "$SOCK" capture-pane -p -t cartest | grep -q -F '^['; }
check "stop: Escape was sent to the strategist session (the pane echoes ^[)" pane_esc
req POST "/v1/runs/$R3/complete" "${auth[@]}" "${J[@]}" -d '{"status": "completed", "output": "late"}'
check "stop: completing an interrupted run is 409" is "$CODE/$(jget error code)" "409/not_running"
req POST /stop "${auth[@]}" -H "Content-Length: 0"     # an HTTP client's POST with an empty body says it this way
check "stop: with Content-Length: 0 and no Content-Type, 200 and STOP acknowledged" is "$CODE/$(jget stopped)" "200/True"

kill "$RD"; wait "$RD" 2>/dev/null
req POST /v1/runs "${auth[@]}" "${J[@]}" -d '{"input": "are you there"}'
R4="$(jget run_id)"
req POST /stop "${auth[@]}"
check "stop with robotd down: 502, stopped false, robotd_down" \
    is "$CODE/$(jget stopped)/$(jget robotd error)" "502/False/robotd_down"
req GET "/v1/runs/$R4" "${auth[@]}"
check "stop with robotd down: runs still marked interrupted" is "$(jget status)" "interrupted"
req POST /stop "${auth[@]}" "${cf[@]}"
check "cf headers: POST /stop with them is handled (502 robotd_down here, not refused)" \
    is "$CODE/$(jget robotd error)" "502/robotd_down"

# ---------------- persistence ----------------
check "runs file on disk has the runs" grep -q "$RID" "$T/state/voice_runs.json"
no_token() { ! grep -q -F -e "$TOKEN" "$T/state/voice_adapter.log"; }
check "the adapter log never contains the token" no_token
no_cf() { ! grep -q -F -e "$CF_SECRET" "$T/state/voice_adapter.log"; }
check "the adapter log never contains the CF-Access secret" no_cf

# ---------------- timeout ----------------
# A second adapter with a 2 s run timeout and its own state folder, holding an old-format timed_out run.
mkdir -p "$T/state2"
cat > "$T/state2/voice_runs.json" <<'JSON'
{"schema": "voice-runs/1", "version": 1, "keys": {}, "runs": {"run_old": {"run_id": "run_old", "status": "timed_out",
 "input": "old", "created": "2026-10-23T00:00:00-07:00", "updated": "2026-10-23T00:10:00-07:00", "output": null,
 "error": null, "created_t": 1792738800}}}
JSON
URL1="$URL"; PORT2=18081; URL="http://127.0.0.1:$PORT2"
"$PY" "$REPO/pi/voice_adapter.py" --host 127.0.0.1 --port $PORT2 --state-dir "$T/state2" --session cartest \
    --tmux "$TMUX_BIN" --tmux-socket "$SOCK" --run-timeout 2 > "$T/adapter2.out" 2>&1 & PIDS+=($!)
wait_for "curl -s -o /dev/null $URL/v1/models" || { echo "second adapter did not start"; cat "$T/adapter2.out"; exit 2; }
auth2=(-H "Authorization: Bearer $(cat "$T/state2/voice_token")")
req POST /v1/runs "${auth2[@]}" "${J[@]}" -d '{"input": "nobody will answer this"}'
RTO="$(jget run_id)"
sleep 2.5
req GET "/v1/runs/$RTO" "${auth2[@]}"
check "timeout: a run not completed in time is failed, \"Timed out after 10 minutes\"" \
    is "$CODE/$(jget status)/$(jget error)" "200/failed/Timed out after 10 minutes"
check "reason: a timed-out run has reason timeout" is "$(jget reason)" "timeout"
check "why: a timed-out run has why run_timeout" is "$(jget why)" "run_timeout"
req POST "/v1/runs/$RTO/complete" "${auth2[@]}" "${J[@]}" -d '{"status": "completed", "output": "late"}'
check "timeout: completing it afterwards is 409 not_running" is "$CODE/$(jget error code)" "409/not_running"
req GET /v1/runs/run_old "${auth2[@]}"
check "timeout: an old timed_out run on disk reads as failed with the same error" \
    is "$(jget status)/$(jget error)" "failed/Timed out after 10 minutes"
check "timeout: the status timed_out is never sent" bash -c "! grep -q timed_out '$T/body'"
URL="$URL1"

echo
if [ "$FAILS" -eq 0 ]; then echo "ALL TESTS PASSED"; else echo "FAILED: $FAILS"; fi
[ "$FAILS" -eq 0 ]
