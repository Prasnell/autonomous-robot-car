#!/bin/bash
# End-to-end: the real strategist (Claude Code in pi/strategist) and two boxes in the way home (2026-11-01: intent
# and narration only). The simulated car (sim_car.py: test tag 10 raised on the home box) stands in a room with two
# boxes that block the straight drive home but not the camera's view of the tag at the start. Per layout, "go home"
# is posted to the voice adapter as the remote does; the strategist reads get_world_state and calls go_home, which
# goes round the boxes by itself. Checks per layout:
#   - the run completes; the spoken output is short and plain
#   - go_home called once; no follow_path, turn, drive or arc; no plan spoken (go_home speaks for itself)
#   - go_home arrived; true front gap 75 +/- 25 mm; no Tier 0 stop; the closest pass is printed (contact allowed)
# Layouts 1 to 3 start with the heading anchored (robotctl tag_seen at the truth); layout 4 is layout 1 with the
# heading unknown: go_home needs no heading, so the checks are the same.
# Nothing here can reach the real car or the real strategist (same isolation as test_strategist_e2e.sh: temporary
# state folder and socket, the fake's pseudo-terminal, tmux session car_boxes on its own server, adapter on
# 127.0.0.1:18091, --strict-mcp-config). Uses the Claude API: one task per layout. About 3 to 8 minutes.
#
# Usage: pi/tools/test_strategist_boxes.sh [layout ...]     layouts: 1 2 3 4 (default all)
#        KEEP=1 keeps the temporary folder.

set -u
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
PY="$HOME/venvs/robot/bin/python"
CLAUDE="$(command -v claude || echo "$HOME/.local/bin/claude")"
MODEL="${MODEL:-claude-opus-5-5}"
PORT=18091
URL="http://127.0.0.1:$PORT"
T="$(mktemp -d /tmp/boxes.XXXXXX)"
SOCK="boxes_$$"
SESSION=car_boxes
RUN_WAIT_S=300
PIDS=()
FAILS=0
TMUX_BIN="${TMUX_BIN:-tmux}"
# start pose (rear axle, home frame) | boxes x,y (upright tissue boxes, 120 wide, 90 deep, 230 tall)
declare -A START=([1]="3205,0,180" [2]="2600,-250,178" [3]="2500,300,-172" [4]="3205,0,180")
declare -A BOXES=([1]="2300,-90;1250,130" [2]="1750,-110;1150,60" [3]="1700,300;1100,-60" [4]="2300,-90;1250,130")
                                                       # 1 and 4: the test sheet's; 2: B hidden behind A
declare -A UNKNOWN=([4]=1)                             # the heading left unknown (no anchor) in these layouts
if [ $# -gt 0 ]; then LAYOUTS=("$@"); else LAYOUTS=(1 2 3 4); fi

cleanup() {
    "$TMUX_BIN" -L "$SOCK" kill-server 2>/dev/null
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    wait 2>/dev/null
    if [ "${KEEP:-0}" = 1 ]; then echo "kept $T"; else rm -rf "$T"; fi
}
trap cleanup EXIT

for need in curl "$TMUX_BIN"; do command -v "$need" >/dev/null || { echo "$need not found"; exit 2; }; done
[ -x "$PY" ] || { echo "no robot venv at $PY"; exit 2; }
[ -x "$CLAUDE" ] || { echo "claude not found"; exit 2; }

check() { local label="$1"; shift; if "$@"; then echo "[ok] $label"; else echo "[WRONG] $label"; FAILS=$((FAILS + 1)); fi; }
jf() { python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); [d:=d[k] for k in sys.argv[2:]]; print(d)' "$@" 2>/dev/null; }
wait_for() { local n=$(( ${2:-10} * 10 )); for _ in $(seq 1 "$n"); do eval "$1" && return 0; sleep 0.1; done; return 1; }

# Planner records after line $1: "name accepted" per call, in order.
calls_after() {
    python3 -c 'import json,sys
for i, l in enumerate(open(sys.argv[1])):
    if i >= int(sys.argv[2]):
        r = json.loads(l)
        print(r["response"]["tool_call"]["name"], int(r["validation"]["accepted"]))' "$RUN_DIR/planner.jsonl" "$1" 2>/dev/null
}

for L in "${LAYOUTS[@]}"; do
    [ -n "${START[$L]:-}" ] || { echo "no layout $L"; FAILS=$((FAILS + 1)); continue; }
    echo "=== layout $L: car at ${START[$L]}, boxes ${BOXES[$L]}"
    D="$T/l$L"
    mkdir -p "$D"
    python3 "$REPO/pi/sim/sim_car.py" --state-dir "$D/state" --runs-dir "$D/runs" --test-tags --start "${START[$L]}" \
        --boxes "${BOXES[$L]}" --voice wav --tag boxes > "$D/sim_car.out" 2>&1 & SIM=$!; PIDS+=($SIM)
    wait_for "[ -S '$D/state/robotd.sock' ] && [ -e '$D/state/truth.json' ]" 15 \
        || { echo "sim car did not start"; cat "$D/sim_car.out"; FAILS=$((FAILS + 1)); continue; }
    RUN_DIR="$(ls -d "$D"/runs/*-boxes | head -1)"
    if [ -z "${UNKNOWN[$L]:-}" ]; then          # anchored earlier (at 1.5 m, then carried): the truth pose
        IFS=, read -r ax ay ah <<< "${START[$L]}"
        python3 "$REPO/pi/tools/robotctl.py" --state-dir "$D/state" tag_seen tag_id=0 x_mm="$ax" y_mm="$ay" \
            theta_deg="$ah" distance_mm="$(python3 -c "import math; print(round(math.hypot($ax, $ay)))")" \
            > "$D/anchor.out" 2>&1 || { echo "anchor failed"; cat "$D/anchor.out"; FAILS=$((FAILS + 1)); continue; }
    fi
    "$PY" "$REPO/pi/voice_adapter.py" --host 127.0.0.1 --port $PORT --state-dir "$D/state" --session $SESSION \
        --tmux "$TMUX_BIN" --tmux-socket "$SOCK" > "$D/adapter.out" 2>&1 & AD=$!; PIDS+=($AD)
    wait_for "curl -s -o /dev/null $URL/v1/models" 10 || { echo "adapter did not start"; cat "$D/adapter.out"; exit 2; }
    AUTH=(-H "Authorization: Bearer $(cat "$D/state/voice_token")")
    cat > "$D/mcp.json" <<EOF
{"mcpServers": {"robot": {"command": "$PY", "args": ["$REPO/pi/mcp_server.py", "--state-dir", "$D/state",
 "--adapter", "$URL"], "env": {"ROBOT_MODEL_NAME": "$MODEL"}}}}
EOF
    "$TMUX_BIN" -L "$SOCK" new-session -d -s $SESSION -c "$REPO/pi/strategist" -x 200 -y 50 \
        "$CLAUDE --model $MODEL --mcp-config '$D/mcp.json' --strict-mcp-config"
    echo "watch it: tmux -L $SOCK attach -t $SESSION   (folder $D)"
    pane() { "$TMUX_BIN" -L "$SOCK" capture-pane -p -t $SESSION; }
    wait_for "pane | grep -q '^❯'" 60 || { echo "the strategist did not reach its prompt:"; pane; exit 2; }
    sleep 2
    P0=$(wc -l < "$RUN_DIR/planner.jsonl" 2>/dev/null || echo 0)
    T0=$(grep -c " TIER0 " "$RUN_DIR/bridge.log")
    curl -s -o "$D/post.json" -X POST "$URL/v1/runs" "${AUTH[@]}" -H "Content-Type: application/json" \
        -H "Idempotency-Key: boxes-$$-$L" -d '{"input": "go home"}'
    RID="$(jf "$D/post.json" run_id)"
    t0=$(date +%s); st=""
    while [ -n "$RID" ] && [ $(( $(date +%s) - t0 )) -lt $RUN_WAIT_S ]; do
        sleep 3
        curl -s -o "$D/run.json" "$URL/v1/runs/$RID" "${AUTH[@]}"
        st="$(jf "$D/run.json" status)"
        [ "$st" != running ] && break
    done
    out="$(jf "$D/run.json" output)"
    echo "    status $st after $(( $(date +%s) - t0 )) s, spoken: \"$out\""
    calls_after "$P0" > "$D/calls.txt"
    echo "    calls: $(awk '{printf "%s%s ", $1, ($2 == 1 ? "" : "(refused)")}' "$D/calls.txt")"
    grep -h 'say event=speak' "$RUN_DIR/voice.log" 2>/dev/null | sed 's/^/    car said: /' | cut -c1-200
    check "layout $L: run completed" [ "$st" = completed ]
    words=$(echo "$out" | wc -w)
    check "layout $L: spoken output short ($words words) and plain" bash -c "[ $words -ge 1 ] && [ $words -le 30 ] && \
        ! echo \"\$0\" | grep -qiE '[*#\`_|{}]|millimet|follow_path|go_home|complete_run'" "$out"
    check "layout $L: intent only: go_home called once, and no follow_path, turn, drive or arc" python3 -c 'import sys
seq = [l.split() for l in open(sys.argv[1])]
names = [n for n, a in seq]
sys.exit(not (names.count("go_home") == 1 and not set(names) & {"follow_path", "turn", "drive", "arc"}))' "$D/calls.txt"
    check "layout $L: no plan spoken for go_home (it speaks for itself)" bash -c "! grep -q '^speak ' '$D/calls.txt'"
    check "layout $L: go_home arrived" grep -q "go_home event=end why=arrived" "$RUN_DIR/controller.log"
    gap="$(jf "$D/state/truth.json" front_gap_mm)"
    check "layout $L: true front gap $gap mm (75 +/- 25)" python3 -c "import sys; sys.exit(abs(${gap:-999} - 75) > 25)"
    check "layout $L: no Tier 0 stop during the run" [ "$(grep -c " TIER0 " "$RUN_DIR/bridge.log")" -eq "$T0" ]
    echo "    closest pass: $(jf "$D/state/truth.json" min_box_gap_mm) mm ($(jf "$D/state/truth.json" min_box_name)); contact with a box is allowed"
    check "layout $L: robotd ran on the fake's pseudo-terminal" bash -c "! grep -q ttyAMA '$RUN_DIR/meta.json'"
    "$TMUX_BIN" -L "$SOCK" kill-server 2>/dev/null
    kill "$AD" "$SIM" 2>/dev/null; wait "$AD" "$SIM" 2>/dev/null
done

echo
if [ "$FAILS" -eq 0 ]; then echo "ALL TESTS PASSED"; else echo "FAILED: $FAILS"; fi
[ "$FAILS" -eq 0 ]
