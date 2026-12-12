#!/bin/bash
# Tests demo_up.sh, demo_status.sh and demo_down.sh against the fake ESP32, a folder of JPEGs for the camera, a
# temporary state and runs folder, HTTP port 18095 on 127.0.0.1 (the joystick on 18096), a tmux server of its own and a stand-in for
# Claude Code (a shell that prints the prompt). Never touches /dev/ttyAMA0, ~/robot_state, port 8080 or the
# session "car"; safe while the real demo runs. About 1 minute.
#
#   pi/tools/test_demo.sh          KEEP=1 keeps the temporary folder
set -u
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
T="$(mktemp -d /tmp/demo_t.XXXXXX)"
FAILS=0
PIDS=()
export DEMO_SERIAL="$T/fake" DEMO_CAMERA="$T/frames" DEMO_STATE_DIR="$T/state" DEMO_RUNS_DIR="$T/runs" \
    DEMO_HTTP_PORT=18095 DEMO_JOY_PORT=18096 DEMO_HTTP_HOST=127.0.0.1 DEMO_TMUX_SOCKET="demo_t_$$" DEMO_SESSION=car_t DEMO_VOICE=off \
    DEMO_STRATEGIST_CMD="bash -c 'echo; echo ❯; exec sleep 3600'"
unset ROBOT_TAGS
# The speaker step must not touch the real speaker: a fake card list (the speaker on card 3, so it is found by name,
# not number) and a fake amixer that logs what it was asked.
mkdir -p "$T/bin"
printf '%s\n' ' 0 [vc4hdmi0       ]: vc4-hdmi - vc4-hdmi-0' '                      vc4-hdmi-0' \
    ' 3 [UACDemoV10     ]: USB-Audio - UACDemoV1.0' \
    '                      Jieli Technology UACDemoV1.0 at usb-xhci-hcd.1-2, full speed' > "$T/cards"
printf '%s\n' '#!/bin/bash' "echo \"\$*\" >> '$T/amixer.log'" \
    "case \"\$*\" in *scontrols*) echo \"Simple mixer control 'PCM',0\" ;; *sget*) echo '  Mono: Playback 118 [80%] [on]' ;; esac" \
    > "$T/bin/amixer"
chmod +x "$T/bin/amixer"
export DEMO_SPEAKER_ARGS="--cards-file $T/cards --amixer $T/bin/amixer"
UP="$REPO/pi/tools/demo_up.sh" DOWN="$REPO/pi/tools/demo_down.sh" STATUS="$REPO/pi/tools/demo_status.sh"

cleanup() {
    "$DOWN" > /dev/null 2>&1
    tmux -L "$DEMO_TMUX_SOCKET" kill-server 2>/dev/null
    for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
    wait 2>/dev/null
    if [ "${KEEP:-0}" = 1 ]; then echo "kept $T"; else rm -rf "$T"; fi
}
trap cleanup EXIT
check() {   # check "label" <condition command...>
    local label="$1"; shift
    if "$@"; then echo "[ok] $label"; else echo "[WRONG] $label"; FAILS=$((FAILS + 1)); fi
}
has() { grep -qF -- "$2" "$1"; }
wait_for() { for _ in $(seq 1 $(( ${2:-10} * 10 ))); do eval "$1" && return 0; sleep 0.1; done; return 1; }

python3 "$REPO/pi/sim/fake_esp32.py" --link "$DEMO_SERIAL" > "$T/fake.out" 2>&1 & PIDS+=($!)
mkdir -p "$DEMO_CAMERA"
python3 -c 'import cv2, numpy as np, sys
for i in range(5):
    cv2.imwrite(f"{sys.argv[1]}/{i:03d}.jpg", np.full((360, 640, 3), 40 * i, np.uint8))' "$DEMO_CAMERA"
wait_for "[ -e '$DEMO_SERIAL' ]" 5 || { echo "fake ESP32 did not start"; cat "$T/fake.out"; exit 2; }
TAGS_SUM="$(sha256sum "$REPO/pi/config/tags.yaml")"   # a checksum, so it works outside a git checkout too

# ---------------- up ----------------
"$UP" --max-speed 275 > "$T/up1.out" 2>&1; rc=$?
cat "$T/up1.out" | sed 's/^/    /'
check "demo_up: exit 0 and OK" bash -c "[ $rc -eq 0 ] && grep -q '^demo_up: OK' '$T/up1.out'"
for s in "checks " "speaker " "robotd " "voice adapter " "strategist "; do
    check "demo_up: step ${s% } ok" grep -q "^$s *ok" "$T/up1.out"
done
check "demo_up: Wi-Fi IP and MAC printed" grep -qE "^Pi: +IP [0-9.]+ on \w+, MAC ([0-9a-f]{2}:){5}[0-9a-f]{2}" "$T/up1.out"
check "demo_up: speaker found by name (card id, not number), set to 80%, card and level printed" \
    bash -c "grep -q '^speaker  *ok (speaker card UACDemoV10 (card 3, Jieli' '$T/up1.out' && grep -q '^Speaker: speaker card UACDemoV10.*PCM 80%' '$T/up1.out' && grep -qx -- '-c UACDemoV10 -q sset PCM 80%' '$T/amixer.log'"
check "demo_up: robotd gets --volume 80" python3 -c "import json,sys,glob
a = json.load(open(glob.glob('$DEMO_RUNS_DIR/*-demo/meta.json')[0]))['args']
sys.exit(a.get('volume') != 80)"
check "demo_up: token file path printed" has "$T/up1.out" "Token:   $DEMO_STATE_DIR/voice_token"
TOKEN="$(cat "$DEMO_STATE_DIR/voice_token")"
check "demo_up: the token itself is never printed" bash -c "! grep -qF -- '$TOKEN' '$T/up1.out' '$DEMO_STATE_DIR/demo/'*"
check "demo_up: every log path printed" bash -c "grep -cE '^(Logs:)? +(robotd console|robotd events|controller \(10 Hz\)|car voice|adapter console|adapter requests|strategist) ' '$T/up1.out' | grep -qx 7"
META="$(ls "$DEMO_RUNS_DIR"/*-demo/meta.json)"
check "robotd: --camera, --tags test, --max-speed 275, on the fake port" python3 -c "import json,sys
a = json.load(open('$META'))['args']
sys.exit(not (a['camera'] == '$DEMO_CAMERA' and a['tags'] == 'test' and a['max_speed'] == 275 and a['port'] == '$DEMO_SERIAL'))"
check "robotd: tag 10 plays home" has "$T/up1.out" "home is tag 10"
check "tags.yaml not edited" bash -c "[ \"\$(sha256sum '$REPO/pi/config/tags.yaml')\" = '$TAGS_SUM' ]"
"$STATUS" > "$T/st1.out" 2>&1; rc=$?
sed 's/^/    /' "$T/st1.out"
check "demo_status: exit 0 with all three up" bash -c "[ $rc -eq 0 ] && grep -q '^robotd *up: mode REMOTE' '$T/st1.out' && grep -q 'GET /v1/models 200' '$T/st1.out' && grep -q '^strategist *up' '$T/st1.out'"

# ---------------- again: skips what is up; other settings refused ----------------
"$UP" --max-speed 275 > "$T/up2.out" 2>&1; rc=$?
check "demo_up again: OK, all three already running" bash -c "[ $rc -eq 0 ] && [ \$(grep -c 'already running' '$T/up2.out') -eq 3 ]"
"$UP" --max-speed 400 > "$T/up3.out" 2>&1; rc=$?
check "demo_up with another --max-speed while up: FAILED at checks" bash -c "[ $rc -eq 1 ] && grep -q 'FAILED at checks' '$T/up3.out' && grep -q 'demo_down.sh first' '$T/up3.out'"

# ---------------- down ----------------
RPID="$(cat "$DEMO_STATE_DIR/demo/robotd.pid")" APID="$(cat "$DEMO_STATE_DIR/demo/adapter.pid")"
"$DOWN" > "$T/down.out" 2>&1; rc=$?
sed 's/^/    /' "$T/down.out"
check "demo_down: exit 0, STOP sent first, robotd clean" bash -c "[ $rc -eq 0 ] && head -1 '$T/down.out' | grep -q 'STOP sent (acked True)' && grep -q 'shut down clean' '$T/down.out'"
check "demo_down: robotd, adapter and session gone" bash -c "! kill -0 $RPID 2>/dev/null && ! kill -0 $APID 2>/dev/null && ! tmux -L '$DEMO_TMUX_SOCKET' has-session -t =car_t 2>/dev/null"
check "demo_down: robotd.log says shutdown clean=1" bash -c "grep -q ' shutdown clean=1' \$(dirname '$META')/robotd.log"
"$STATUS" > "$T/st2.out" 2>&1; rc=$?
check "demo_status after down: not 0, all three down" bash -c "[ $rc -ne 0 ] && [ \$(grep -c ' down$' '$T/st2.out') -eq 3 ]"

# ---------------- quiet (night testing) ----------------
: > "$T/amixer.log"
"$UP" --volume 70 --quiet > "$T/upq.out" 2>&1; rc=$?
check "demo_up --quiet (even with --volume 70): OK, speaker set to 15%, robotd --volume 15" bash -c "[ $rc -eq 0 ] && grep -qx -- '-c UACDemoV10 -q sset PCM 15%' '$T/amixer.log' && ! grep -q 'PCM 80%\|PCM 70%' '$T/amixer.log' && python3 -c \"import json,sys,glob,os
m = max(glob.glob('$DEMO_RUNS_DIR/*-demo/meta.json'), key=os.path.getmtime)
sys.exit(json.load(open(m))['args'].get('volume') != 15)\""
"$DOWN" > /dev/null 2>&1

# ---------------- the phone joystick (stage 3) ----------------
"$UP" --quiet --joystick > "$T/upj.out" 2>&1; rc=$?
JPID="$(cat "$DEMO_STATE_DIR/demo/joystick.pid" 2>/dev/null)"
check "demo_up --joystick: OK, joystick step ok, URL printed" bash -c "[ $rc -eq 0 ] && grep -q '^joystick *ok' '$T/upj.out' && grep -q '^Joystick: http://.*:18096' '$T/upj.out'"
check "joystick: the page answers, robotd's teleop state through it" bash -c "curl -s -m 3 http://127.0.0.1:18096/ | grep -q STOP && curl -s -m 3 http://127.0.0.1:18096/state | grep -q '\"active\": false'"
"$STATUS" > "$T/stj.out" 2>&1
check "demo_status: shows the joystick" grep -q "^joystick *up (pid $JPID), port 18096 answers 200" "$T/stj.out"
"$DOWN" > "$T/downj.out" 2>&1; rc=$?
check "demo_down: stops the joystick too" bash -c "[ $rc -eq 0 ] && grep -q '^joystick: stopped' '$T/downj.out' && ! kill -0 $JPID 2>/dev/null"

# ---------------- refusals ----------------
python3 -c 'import sys, time; f = open(sys.argv[1], "rb", buffering=0); time.sleep(60)' "$DEMO_SERIAL" & HOLD=$!
sleep 0.3
"$UP" > "$T/up4.out" 2>&1; rc=$?
kill $HOLD; wait $HOLD 2>/dev/null
check "something holds the port: FAILED at checks, names it, nothing started" bash -c "[ $rc -eq 1 ] && grep -q 'FAILED at checks' '$T/up4.out' && grep -q 'is held by' '$T/up4.out' && grep -q '$HOLD' '$T/up4.out' && ! grep -q 'Still running' '$T/up4.out'"

mkdir -p "$T/bin"; printf 'import time\ntime.sleep(60)\n' > "$T/bin/s06_floor.py"
python3 "$T/bin/s06_floor.py" & FLOOR=$!
sleep 0.3
"$UP" > "$T/up5.out" 2>&1; rc=$?
kill $FLOOR; wait $FLOOR 2>/dev/null
check "s06_floor.py running (port not yet open): FAILED at checks" bash -c "[ $rc -eq 1 ] && grep -q 'FAILED at checks' '$T/up5.out' && grep -q 's06_floor.py' '$T/up5.out'"
python3 "$T/bin/s06_floor.py" --port /tmp/elsewhere & FLOOR=$!
cp "$T/bin/s06_floor.py" "$T/bin/test_robotd.py"; python3 "$T/bin/test_robotd.py" & TRD=$!   # a test, not robotd

python3 -m http.server 18095 --bind 127.0.0.1 > /dev/null 2>&1 & WEB=$!
wait_for "[ -n \"\$(ss -ltnH 'sport = :18095')\" ]" 5
"$UP" > "$T/up6.out" 2>&1; rc=$?
kill $WEB $FLOOR $TRD; wait $WEB $FLOOR $TRD 2>/dev/null
check "port in use: FAILED at checks; a tool on another --port and test_robotd.py are not counted" bash -c "[ $rc -eq 1 ] && grep -q 'port 18095 is in use' '$T/up6.out' && ! grep -q 'test_robotd' '$T/up6.out'"

DEMO_SERIAL="$T/no_such_port" "$UP" > "$T/up7.out" 2>&1; rc=$?
check "no ESP32: FAILED at robotd with robotd's last lines" bash -c "[ $rc -eq 1 ] && grep -q 'FAILED at robotd' '$T/up7.out' && grep -q 'robotd exited' '$T/up7.out'"
"$DOWN" > /dev/null 2>&1

echo
if [ "$FAILS" -eq 0 ]; then echo "ALL TESTS PASSED"; else echo "FAILED: $FAILS"; fi
[ "$FAILS" -eq 0 ]
