#!/bin/bash
# End-to-end test from the voice adapter's side, with the real strategist (Claude Code) and the simulated car.
#
#   POST /v1/runs "go home"  ->  adapter types "[voice run=<id>] go home" into the strategist's tmux session
#   ->  Claude Code in pi/strategist (its real CLAUDE.md and settings) calls get_world_state, go_home and
#   complete_run through the robot MCP server  ->  robotd drives the fake ESP32 (sim_car.py: test tag 10 plays home)
#   ->  the run is completed with a short spoken sentence.
#
# Then the same for "drive home" and "go back to your base", the car carried away from home before each. Checks per
# phrasing: the run completes with status completed; the spoken output is short and plain (at most 30 words, no
# markdown, no millimetres, no tool names); go_home was called and complete_run once; the behavior arrived; the
# car's true front gap is 75 mm +/- 25; the controller logged the VEL to UNTIL handoff under one VEL's duration;
# the car said "Heading home." and nothing about the docking or the finish (the remote reads the result).
#
# Then the voice remote's stop button: "go home" posted as the remote does (an Idempotency-Key, sent twice, polled
# every 5 s), and once the car is moving, POST /stop with only the Bearer header. The car stops short of home,
# go_home ends with why=stopped, the run is interrupted and stays so, and a new "go home" still completes and docks.
#
# Nothing here can reach the real car or the real strategist: robotd's state folder and control socket are in a
# temporary folder (never ~/robot_state/robotd.sock), the serial port is the fake's pseudo-terminal (never
# /dev/ttyAMA0), the tmux session is "car_e2e" on its own tmux server (never "car"), the adapter listens on
# 127.0.0.1:18090 only, and the strategist loads only this test's MCP config (--strict-mcp-config).
#
# Uses the Claude API (three short tasks with the strategist's model). About 2 to 5 minutes.
#
# Usage: pi/tools/test_strategist_e2e.sh [phrase ...]      (default: the three phrasings above)
#        KEEP=1 keeps the temporary folder and leaves nothing running; tmux attach is printed while it runs.

set -u
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
PY="$HOME/venvs/robot/bin/python"
CLAUDE="$(command -v claude || echo "$HOME/.local/bin/claude")"
MODEL="${MODEL:-claude-opus-5-5}"
PORT=18090
URL="http://127.0.0.1:$PORT"
T="$(mktemp -d /tmp/e2e.XXXXXX)"       # short: a Unix socket path must stay under 108 bytes
SOCK="e2e_$$"
SESSION=car_e2e
RUN_WAIT_S=240
PIDS=()
FAILS=0
if [ $# -gt 0 ]; then PHRASES=("$@"); else PHRASES=("go home" "drive home" "go back to your base"); fi
STARTS=("1500,150,174" "2200,-400,165" "1800,500,-170")

cleanup() {
    "$TMUX_BIN" -L "$SOCK" kill-server 2>/dev/null
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    wait 2>/dev/null
    if [ "${KEEP:-0}" = 1 ]; then echo "kept $T"; else rm -rf "$T"; fi
}
trap cleanup EXIT
TMUX_BIN="${TMUX_BIN:-tmux}"

command -v curl >/dev/null || { echo "curl is not installed"; exit 2; }
command -v "$TMUX_BIN" >/dev/null || { echo "tmux not found"; exit 2; }
[ -x "$PY" ] || { echo "no robot venv at $PY"; exit 2; }
[ -x "$CLAUDE" ] || { echo "claude not found"; exit 2; }

check() {   # check "label" <condition command...>
    local label="$1"; shift
    if "$@"; then echo "[ok] $label"; else echo "[WRONG] $label"; FAILS=$((FAILS + 1)); fi
}
jf() { python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); [d:=d[k] for k in sys.argv[2:]]; print(d)' "$@" 2>/dev/null; }
wait_for() { local n=$(( ${2:-10} * 10 )); for _ in $(seq 1 "$n"); do eval "$1" && return 0; sleep 0.1; done; return 1; }

# ---------------- start everything ----------------
python3 "$REPO/pi/sim/sim_car.py" --state-dir "$T/state" --runs-dir "$T/runs" --test-tags --start "${STARTS[0]}" --voice wav \
    > "$T/sim_car.out" 2>&1 & PIDS+=($!)
wait_for "[ -S '$T/state/robotd.sock' ] && [ -e '$T/state/truth.json' ]" 15 \
    || { echo "sim car did not start"; cat "$T/sim_car.out"; exit 2; }
RUN_DIR="$(ls -d "$T"/runs/*-e2e | head -1)"

"$PY" "$REPO/pi/voice_adapter.py" --host 127.0.0.1 --port $PORT --state-dir "$T/state" --session $SESSION \
    --tmux "$TMUX_BIN" --tmux-socket "$SOCK" > "$T/adapter.out" 2>&1 & PIDS+=($!)
wait_for "curl -s -o /dev/null $URL/v1/models" 10 || { echo "adapter did not start"; cat "$T/adapter.out"; exit 2; }
AUTH=(-H "Authorization: Bearer $(cat "$T/state/voice_token")")

cat > "$T/mcp.json" <<EOF
{"mcpServers": {"robot": {"command": "$PY", "args": ["$REPO/pi/mcp_server.py", "--state-dir", "$T/state",
 "--adapter", "$URL"], "env": {"ROBOT_MODEL_NAME": "$MODEL"}}}}
EOF
"$TMUX_BIN" -L "$SOCK" new-session -d -s $SESSION -c "$REPO/pi/strategist" -x 200 -y 50 \
    "$CLAUDE --model $MODEL --mcp-config '$T/mcp.json' --strict-mcp-config"
echo "watch it: tmux -L $SOCK attach -t $SESSION   (folder $T)"
pane() { "$TMUX_BIN" -L "$SOCK" capture-pane -p -t $SESSION; }
if ! wait_for "pane | grep -q '^❯'" 60; then
    echo "the strategist did not reach its prompt (a dialog?):"; pane; exit 2
fi
sleep 2                                 # let the MCP server connect

calls() {   # accepted calls of one tool in the planner record
    python3 -c 'import json,sys
n = 0
try:
    for l in open(sys.argv[1]):
        r = json.loads(l)
        n += r["response"]["tool_call"]["name"] == sys.argv[2] and r["validation"]["accepted"]
except OSError:
    pass
print(n)' "$RUN_DIR/planner.jsonl" "$1"
}

# ---------------- one voice run per phrasing ----------------
for i in "${!PHRASES[@]}"; do
    phrase="${PHRASES[$i]}"
    start="${STARTS[$((i % ${#STARTS[@]}))]}"
    if [ "$i" -gt 0 ]; then
        echo "$start" > "$T/state/carry"
        wait_for "[ ! -e '$T/state/carry' ]" 5
        sleep 1                         # a few sightings from the new place
    fi
    echo "--- \"$phrase\" (car at $start)"
    gh0=$(calls go_home); cr0=$(calls complete_run); ho0=$(grep -c "event=handoff.*vel_to_ack" "$RUN_DIR/controller.log" 2>/dev/null); ho0=${ho0:-0}
    body="$(python3 -c 'import json,sys; print(json.dumps({"input": sys.argv[1]}))' "$phrase")"
    curl -s -o "$T/post.json" -X POST "$URL/v1/runs" "${AUTH[@]}" -H "Content-Type: application/json" -d "$body"
    RID="$(jf "$T/post.json" run_id)"
    [ -n "$RID" ] || { echo "POST failed: $(cat "$T/post.json")"; FAILS=$((FAILS + 1)); continue; }
    t0=$(date +%s)
    while :; do
        curl -s -o "$T/run.json" "$URL/v1/runs/$RID" "${AUTH[@]}"
        st="$(jf "$T/run.json" status)"
        [ "$st" != "running" ] && break
        [ $(( $(date +%s) - t0 )) -ge $RUN_WAIT_S ] && break
        sleep 1
    done
    out="$(jf "$T/run.json" output)"
    secs=$(( $(date +%s) - t0 ))
    echo "    status $st after $secs s, spoken: \"$out\""
    check "\"$phrase\": run completed" [ "$st" = "completed" ]
    words=$(echo "$out" | wc -w)
    check "\"$phrase\": spoken output is short ($words words, at most 30)" bash -c "[ $words -ge 1 ] && [ $words -le 30 ]"
    plain() { ! echo "$out" | grep -qiE '[*#`_|{}]|^- |[0-9] ?mm\b|millimet|go_home|complete_run|gap_mm|tag_?10\b'; }
    check "\"$phrase\": spoken output is plain (no markdown, millimetres, tool or key names)" plain
    check "\"$phrase\": go_home called, complete_run called once" \
        bash -c "[ $(( $(calls go_home) - gh0 )) -ge 1 ] && [ $(( $(calls complete_run) - cr0 )) -eq 1 ]"
    check "\"$phrase\": the behavior arrived" grep -q "go_home event=end why=arrived" <(tail -n 400 "$RUN_DIR/controller.log")
    gap="$(jf "$T/state/truth.json" front_gap_mm)"
    check "\"$phrase\": true front gap $gap mm (75 +/- 25)" python3 -c "import sys; sys.exit(abs($gap - 75) > 25)"
    ho="$(grep "event=handoff.*vel_to_ack" "$RUN_DIR/controller.log" | tail -1 | sed -n 's/.*vel_to_ack_ms=\([0-9]*\).*/\1/p')"
    check "\"$phrase\": one handoff, last VEL to UNTIL ACK ${ho:-?} ms (under 400)" \
        bash -c "[ $(( $(grep -c "event=handoff.*vel_to_ack" "$RUN_DIR/controller.log") - ho0 )) -eq 1 ] && [ ${ho:-999} -lt 400 ]"
done

# ---------------- the stop button in the middle of a go_home ----------------
echo "--- /stop during \"go home\" (car at 2600,200,172)"
echo "2600,200,172" > "$T/state/carry"
wait_for "[ ! -e '$T/state/carry' ]" 5
sleep 1
L0=$(wc -l < "$RUN_DIR/controller.log")
KEY="remote-$$-1"
POST=(-X POST "$URL/v1/runs" "${AUTH[@]}" -H "Content-Type: application/json" -H "Idempotency-Key: $KEY" -d '{"input": "go home"}')
curl -s -o "$T/post.json" "${POST[@]}"
RID="$(jf "$T/post.json" run_id)"
curl -s -D "$T/hdr" -o "$T/post2.json" "${POST[@]}"         # the remote retries with the same key
check "stop test: the same Idempotency-Key again gives the same run, replayed, not typed twice" \
    bash -c "[ -n '$RID' ] && [ '$(jf "$T/post2.json" run_id)' = '$RID' ] && grep -qi '^idempotent-replayed: true' '$T/hdr'"
ticks() { tail -n +"$((L0 + 1))" "$RUN_DIR/controller.log" | grep -c "go_home event=vel"; }   # every 5th tick
if wait_for "[ \$(ticks) -ge 2 ]" 120; then
    curl -s -o "$T/stop.json" -w '%{http_code}' -X POST "$URL/stop" -H "Authorization: Bearer $(cat "$T/state/voice_token")" > "$T/stop.code"
    check "stop test: POST /stop with only the Bearer header: 200, stopped" \
        bash -c "[ \$(cat '$T/stop.code') = 200 ] && [ '$(jf "$T/stop.json" stopped)' = True ]"
    check "stop test: the go_home run is listed as interrupted" grep -q "$RID" "$T/stop.json"
    sleep 1.5
    p1="$(jf "$T/state/truth.json" x),$(jf "$T/state/truth.json" y)"; sleep 1.5
    p2="$(jf "$T/state/truth.json" x),$(jf "$T/state/truth.json" y)"
    check "stop test: the car stopped (true position $p1, then $p2 1.5 s later)" python3 -c "import math,sys
a, b = [float(v) for v in '$p1'.split(',')], [float(v) for v in '$p2'.split(',')]
sys.exit(math.dist(a, b) > 5)"
    gap="$(jf "$T/state/truth.json" front_gap_mm)"
    check "stop test: stopped short of home (front gap $gap mm, over 300)" python3 -c "import sys; sys.exit($gap <= 300)"
    check "stop test: go_home ended with why=stopped" \
        grep -qE "go_home event=(end|finish) why=stopped" <(tail -n +"$((L0 + 1))" "$RUN_DIR/controller.log")
    for _ in 1 2 3; do                  # the remote polls every 5 s; the strategist may try complete_run meanwhile
        sleep 5
        curl -s -o "$T/run.json" "$URL/v1/runs/$RID" "${AUTH[@]}"
    done
    check "stop test: the run is still interrupted 15 s later" [ "$(jf "$T/run.json" status)" = interrupted ]
else
    echo "    go_home never started moving:"; tail -n 5 "$RUN_DIR/controller.log"; FAILS=$((FAILS + 1))
fi
echo "--- \"go home\" again after the stop"
cr0=$(calls complete_run)
curl -s -o "$T/post.json" -X POST "$URL/v1/runs" "${AUTH[@]}" -H "Content-Type: application/json" \
    -H "Idempotency-Key: remote-$$-2" -d '{"input": "go home"}'
RID2="$(jf "$T/post.json" run_id)"
t0=$(date +%s); st=""
while [ -n "$RID2" ] && [ $(( $(date +%s) - t0 )) -lt $RUN_WAIT_S ]; do
    sleep 5
    curl -s -o "$T/run.json" "$URL/v1/runs/$RID2" "${AUTH[@]}"
    st="$(jf "$T/run.json" status)"
    [ "$st" != running ] && break
done
echo "    status $st after $(( $(date +%s) - t0 )) s, spoken: \"$(jf "$T/run.json" output)\""
check "after the stop: the next \"go home\" completes" [ "$st" = completed ]
gap="$(jf "$T/state/truth.json" front_gap_mm)"
check "after the stop: docked, true front gap $gap mm (75 +/- 25)" python3 -c "import sys; sys.exit(abs($gap - 75) > 25)"
check "after the stop: complete_run called once for it" bash -c "[ $(( $(calls complete_run) - cr0 )) -eq 1 ]"

# ---------------- the car's own voice during go_home ----------------
VLOG="$RUN_DIR/voice.log"
starts=$(grep -c "go_home event=config" "$RUN_DIR/controller.log")       # one per go_home call
said=$(grep -c 'say event=behavior_start text="Heading home."' "$VLOG" 2>/dev/null)
check "voice: \"Heading home.\" said at each go_home start ($said of $starts)" bash -c "[ ${said:-0} -ge 1 ] && [ ${said:-0} -eq $starts ]"
check "voice: nothing said about go_home's docking or finish (the remote reads the result)" \
    bash -c "! grep -qE 'say event=(dock_start|dock_done|dock_failed|behavior_end) ' '$VLOG'"

# ---------------- isolation ----------------
check "the real robotd socket was never this test's" bash -c "[ '$T/state/robotd.sock' != \"\$HOME/robot_state/robotd.sock\" ]"
check "robotd ran on the fake's pseudo-terminal, not /dev/ttyAMA0" bash -c "! grep -q ttyAMA '$RUN_DIR/meta.json'"
if [ "${KEEP:-0}" = 1 ]; then pane > "$T/pane.txt"; fi

echo
if [ "$FAILS" -eq 0 ]; then echo "ALL TESTS PASSED"; else echo "FAILED: $FAILS"; fi
[ "$FAILS" -eq 0 ]
