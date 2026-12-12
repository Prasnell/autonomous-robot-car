#!/bin/bash
# Start the demo (and the voice remote test) with one command, in this order, stopping at the first step that fails:
#
#   0. checks: nothing else holds the serial port (s06_floor.py, record.py, link_test.py, s06_bench.py, another
#      robotd), no other robotd on the control socket, HTTP port 8080 free (calibrate_lens.py also uses it)
#   1. speaker: finds the USB speaker's ALSA card by name (not number) and sets its PCM volume (--volume, default 80%;
#      it comes back low after reboots and replugs); prints the card and the level. No speaker is a warning only.
#   1b. robotd --camera --tags test (tag 10 plays home; tags.yaml is not edited), waits for REMOTE and camera frames;
#      with --yolo it runs in the YOLO venv (pi/tools/vpython) with --yolo --save-frames: scan_360 and approach_object
#   2. the voice adapter on 0.0.0.0:8080
#   2b. with --joystick: the phone joystick page (pi/tools/joystick.py) on 0.0.0.0:8092, talking to robotd only
#   3. the strategist: Claude Code in pi/strategist, tmux session "car"; waits for GET /v1/models to answer 200
#      and for Claude Code's input prompt
#
# Then prints OK (or FAILED at <step>), the Pi's Wi-Fi IP and MAC (for a DHCP reservation on the router), the
# token file's path (never the token) and where every log is. Running it again skips the steps already up.
#
#   pi/tools/demo_up.sh                       # test tags (10 = home), default speed 420 mm/s (med, from 2026-12-07)
#   pi/tools/demo_up.sh --max-speed 275       # robotd --max-speed (default 420, med): the behaviours' cap, 130 to 555 mm/s
#   pi/tools/demo_up.sh --tags full           # the big tags 0 and 1
#   pi/tools/demo_up.sh --volume 65           # speaker volume in percent (default 80, or $DEMO_VOLUME)
#   pi/tools/demo_up.sh --quiet               # speaker at voice.QUIET_VOLUME: night testing, 21:00 to 08:00 (CLAUDE.md)
#   pi/tools/demo_up.sh --yolo                # objects too: "find the orange" (Demo 3); about 2 more cores busy
#   pi/tools/demo_up.sh --film                # filming: frames for the whole of every voice run, GRID at 5 Hz
#                                             # (robotd --film; with or without --yolo; docs/cheatsheet.md, Filming)
#   pi/tools/demo_up.sh --joystick --quiet    # the phone joystick too (http://<pi>:8092, docs/joystick_test_sheet.md)
#   pi/tools/demo_status.sh                   # what is running
#   pi/tools/demo_down.sh                     # stop all three
#
# robotd and the adapter run detached (setsid), so they keep going when the SSH session ends. Their console output
# is in ~/robot_state/demo/. Never moves the car by itself: robotd only holds REMOTE until a tool asks.
set -u
source "$(dirname "$0")/demo_lib.sh"

MAX_SPEED=420                   # med on open floor (decided 2026-11-01); robotd alone defaults to 275
TAGS="${ROBOT_TAGS:-test}"
VOLUME="${DEMO_VOLUME:-80}"
QUIET=0
YOLO=0
FILM=0
JOYSTICK=0
while [ $# -gt 0 ]; do
    case "$1" in
        --max-speed) MAX_SPEED="${2:-}"; shift 2 ;;
        --max-speed=*) MAX_SPEED="${1#*=}"; shift ;;
        --tags) TAGS="${2:-}"; shift 2 ;;
        --tags=*) TAGS="${1#*=}"; shift ;;
        --volume) VOLUME="${2:-}"; shift 2 ;;
        --volume=*) VOLUME="${1#*=}"; shift ;;
        --quiet) QUIET=1; shift ;;
        --yolo) YOLO=1; shift ;;
        --film) FILM=1; shift ;;
        --joystick) JOYSTICK=1; shift ;;
        -h|--help) sed -n '2,29p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *) echo "unknown option $1 (--max-speed MM_S, --tags test|full, --volume PERCENT, --quiet, --yolo, --film, --joystick)"; exit 2 ;;
    esac
done
# night: wins over --volume and $DEMO_VOLUME; the level is robot/voice.py QUIET_VOLUME (one home), which also caps
# every phrase robotd plays during quiet hours whatever demo_up set
[ "$QUIET" = 1 ] && VOLUME="$(cd "$REPO/pi" && python3 -c 'from robot.voice import QUIET_VOLUME; print(QUIET_VOLUME)')"
case "$TAGS" in test|full) ;; *) echo "--tags must be test or full"; exit 2 ;; esac
if [ -n "$MAX_SPEED" ] && ! [[ "$MAX_SPEED" =~ ^[0-9]+$ ]]; then echo "--max-speed takes mm/s, for example 275"; exit 2; fi
if ! [[ "$VOLUME" =~ ^[0-9]+$ ]] || [ "$VOLUME" -gt 100 ]; then echo "--volume takes a percent, 0 to 100"; exit 2; fi

fail() {   # fail <step> <message...>
    local step="$1"; shift
    echo
    echo "demo_up: FAILED at $step"
    for line in "$@"; do echo "  $line"; done
    started=()
    alive "$(pid_of robotd)" && started+=("robotd")
    alive "$(pid_of adapter)" && started+=("voice adapter")
    tm has-session -t "=$SESSION" 2>/dev/null && started+=("strategist")
    if [ ${#started[@]} -gt 0 ]; then
        echo "  Still running: ${started[*]}. Fix the above and run demo_up again (it skips what is up), or demo_down."
    fi
    exit 1
}
step() { printf '%-15s' "$1"; }

mkdir -p "$DEMO_DIR"
WANT_ROBOTD="port=$SERIAL camera=$CAMERA tags=$TAGS max_speed=$MAX_SPEED yolo=$YOLO"

# ---------------- 0. checks ----------------
step "checks"
command -v tmux >/dev/null || fail checks "tmux is not installed: sudo apt install tmux"
command -v curl >/dev/null || fail checks "curl is not installed"
[ -x "$PY" ] || fail checks "no robot venv at $PY (docs/cheatsheet.md, MCP server section)"
[ -n "${DEMO_STRATEGIST_CMD:-}" ] || [ -x "$CLAUDE" ] || fail checks "claude not found"
ROBOTD_PID="$(pid_of robotd)"
if alive "$ROBOTD_PID"; then
    if [ "$(cat "$DEMO_DIR/robotd.args" 2>/dev/null)" != "$WANT_ROBOTD" ]; then
        fail checks "robotd from an earlier demo_up runs with other settings:" \
            "  running: $(cat "$DEMO_DIR/robotd.args" 2>/dev/null)" "  wanted:  $WANT_ROBOTD" \
            "pi/tools/demo_down.sh first."
    fi
else
    ROBOTD_PID=""
    # Anything holding the port. fuser reads /proc; it never opens the device. The fake ESP32 holds its own
    # pseudo-terminal: it is the device side, not a competitor.
    holders=""
    for p in $(fuser "$SERIAL" 2>/dev/null); do
        ps -o args= -p "$p" | grep -q 'sim/fake_esp32\.py' || holders+=" $p"
    done
    holders="${holders# }"
    if [ -n "$holders" ]; then
        fail checks "$SERIAL is held by:" "$(ps -o pid=,args= -p "${holders// /,}" | cut -c1-150)" \
            "Stop it first (Ctrl+C in its terminal)."
    fi
    # Tools that open the port, even if they have not opened it yet (waiting at a prompt). A tool given another
    # --port, or record.py --no-esp32, does not count.
    busy=""
    while read -r pid args; do
        [ "$pid" = "$$" ] && continue
        if [[ " $args " == *" --no-esp32 "* ]]; then continue; fi
        if [[ " $args " =~ \ --port[\ =]([^ ]+) ]] && [ "${BASH_REMATCH[1]}" != "$SERIAL" ]; then continue; fi
        busy+="$pid ${args:0:140}"$'\n'
    # The script must be a whole file name (bare or after a /): test_robotd.py, test_record.py do not count.
    done < <(pgrep -af 'python[0-9.]* (.* )?([^ ]*/)?(s06_floor|s06_bench|s06a_speed|record|link_test|uart_loopback|robotd)\.py( |$)' || true)
    [ -z "$busy" ] || fail checks "these use $SERIAL (or will at their next step):" "$busy" "Stop them first."
    if r="$(robotctl ping)"; then
        fail checks "another robotd answers on $STATE/robotd.sock (not started by demo_up):" \
            "$(robotctl status | jget result.run_dir)" "Stop it (Ctrl+C in its terminal), then demo_up again."
    fi
fi
if ! alive "$(pid_of adapter)" && [ -n "$(ss -ltnH "sport = :$HTTP_PORT" 2>/dev/null)" ]; then
    fail checks "port $HTTP_PORT is in use (calibrate_lens.py's live view, or an adapter started by hand):" \
        "$(ss -ltnpH "sport = :$HTTP_PORT" 2>/dev/null | sed 's/.*users://')"
fi
if [ "$JOYSTICK" = 1 ] && ! alive "$(pid_of joystick)" && [ -n "$(ss -ltnH "sport = :$JOY_PORT" 2>/dev/null)" ]; then
    fail checks "port $JOY_PORT is in use (a joystick.py started by hand?):" \
        "$(ss -ltnpH "sport = :$JOY_PORT" 2>/dev/null | sed 's/.*users://')"
fi
echo "ok (nothing else on $SERIAL, port $HTTP_PORT free)"

# ---------------- 1. speaker ----------------
step "speaker"
# shellcheck disable=SC2086
SPEAKER="$(python3 "$REPO/pi/tools/speaker_volume.py" --level "$VOLUME" $SPEAKER_ARGS 2>&1)" \
    && echo "ok ($SPEAKER)" || echo "WARNING: $SPEAKER (the car will be silent; the demo goes on)"

# ---------------- 1b. robotd ----------------
step "robotd"
if [ -n "$ROBOTD_PID" ]; then
    echo -n "already running (pid $ROBOTD_PID), "
else
    args=(--port "$SERIAL" --tag demo --camera "$CAMERA" --tags "$TAGS" --state-dir "$STATE" --runs-dir "$RUNS")
    args+=(--max-speed "$MAX_SPEED")
    [ -n "${DEMO_VOICE:-}" ] && args+=(--voice "$DEMO_VOICE")
    args+=(--volume "$VOLUME")
    [ "$FILM" = 1 ] && args+=(--film)
    ROBOTD_PY=(python3)
    if [ "$YOLO" = 1 ]; then                    # YOLO needs ultralytics and ncnn: the YOLO venv with the system OpenCV
        args+=(--yolo --save-frames)
        ROBOTD_PY=("$REPO/pi/tools/vpython")
    fi
    : > "$DEMO_DIR/robotd.out"
    setsid "${ROBOTD_PY[@]}" -u "$REPO/pi/robotd.py" "${args[@]}" >> "$DEMO_DIR/robotd.out" 2>&1 < /dev/null &
    ROBOTD_PID=$!
    echo "$ROBOTD_PID" > "$DEMO_DIR/robotd.pid"
    echo "$WANT_ROBOTD" > "$DEMO_DIR/robotd.args"
fi
st=""
for _ in $(seq 1 300); do                       # up to 30 s: YOLO's model load, connect, HELLO, MODE REMOTE, STATUS
    alive "$ROBOTD_PID" || fail robotd "robotd exited. Last lines of $DEMO_DIR/robotd.out:" \
        "$(tail -n 8 "$DEMO_DIR/robotd.out")"
    st="$(robotctl status)" && [ "$(echo "$st" | jget result.mode)" = "REMOTE" ] && break
    st=""
    sleep 0.1
done
[ -n "$st" ] || fail robotd "robotd is running but not in REMOTE after 30 s (no ESP32 answer?)." \
    "Last lines of $DEMO_DIR/robotd.out:" "$(tail -n 8 "$DEMO_DIR/robotd.out")"
latched="$(echo "$st" | jget result.latched)"
[ -z "$latched" ] || fail robotd "robotd is latched ($latched): motion is off. pi/tools/demo_down.sh, check the ESP32, demo_up."
for _ in $(seq 1 50); do                        # up to 5 s for camera frames
    st="$(robotctl status)"
    [ "$(echo "$st" | jget result.vision.frames)" -gt 0 ] 2>/dev/null && break
    sleep 0.1
done
mapfile -t f < <(echo "$st" | jget result.run_dir result.fw result.vision.frames result.home_tag result.vision.error)
RUN_DIR="${f[0]}" FW="${f[1]}" FRAMES="${f[2]}" HOME_TAG="${f[3]}" VERR="${f[4]}"
[ "${FRAMES:-0}" -gt 0 ] 2>/dev/null || fail robotd "no camera frames after 5 s (vision error: ${VERR:-none})." \
    "Is the camera plugged in? v4l2-ctl --list-devices. Is something else using it (record.py, camera_check.py)?"
if [ "$YOLO" = 1 ]; then
    [ "$(echo "$st" | jget result.vision.objects)" = "1" ] || fail robotd "--yolo asked, but robotd runs without object" \
        "detection (an older robotd still up? pi/tools/demo_down.sh, then demo_up --yolo)."
fi
echo "ok (pid $ROBOTD_PID, fw $FW, REMOTE, camera $FRAMES frames, home is tag $HOME_TAG, max speed $MAX_SPEED mm/s$([ "$YOLO" = 1 ] && echo ", YOLO on"))"

# ---------------- 2. voice adapter ----------------
step "voice adapter"
ADAPTER_PID="$(pid_of adapter)"
if alive "$ADAPTER_PID"; then
    echo -n "already running (pid $ADAPTER_PID), "
else
    a=(--host "${DEMO_HTTP_HOST:-0.0.0.0}" --port "$HTTP_PORT" --state-dir "$STATE" --session "$SESSION")
    [ -n "$TMUX_SOCKET" ] && a+=(--tmux-socket "$TMUX_SOCKET")
    : > "$DEMO_DIR/voice_adapter.out"
    setsid "$PY" -u "$REPO/pi/voice_adapter.py" "${a[@]}" >> "$DEMO_DIR/voice_adapter.out" 2>&1 < /dev/null &
    ADAPTER_PID=$!
    echo "$ADAPTER_PID" > "$DEMO_DIR/adapter.pid"
fi
code=000
for _ in $(seq 1 100); do                       # up to 10 s; 503 is fine here (no strategist yet)
    alive "$ADAPTER_PID" || fail "voice adapter" "the adapter exited. Last lines of $DEMO_DIR/voice_adapter.out:" \
        "$(tail -n 8 "$DEMO_DIR/voice_adapter.out")"
    code="$(http_code /v1/models)"
    [ "$code" = 200 ] || [ "$code" = 503 ] && break
    sleep 0.1
done
case "$code" in
    200|503) echo "ok (pid $ADAPTER_PID, listening on port $HTTP_PORT)" ;;
    401) fail "voice adapter" "GET /v1/models answered 401 with the token in $TOKEN_FILE: was the file changed while the adapter ran? demo_down, then demo_up." ;;
    *) fail "voice adapter" "GET /v1/models answered $code after 10 s." "Last lines of $DEMO_DIR/voice_adapter.out:" \
        "$(tail -n 8 "$DEMO_DIR/voice_adapter.out")" ;;
esac

# ---------------- 2b. joystick page ----------------
if [ "$JOYSTICK" = 1 ]; then
    step "joystick"
    JOY_PID="$(pid_of joystick)"
    if alive "$JOY_PID"; then
        echo -n "already running (pid $JOY_PID), "
    else
        : > "$DEMO_DIR/joystick.out"
        setsid python3 -u "$REPO/pi/tools/joystick.py" --serve --state-dir "$STATE" --http-port "$JOY_PORT" \
            >> "$DEMO_DIR/joystick.out" 2>&1 < /dev/null &
        JOY_PID=$!
        echo "$JOY_PID" > "$DEMO_DIR/joystick.pid"
    fi
    code=000
    for _ in $(seq 1 50); do
        alive "$JOY_PID" || fail joystick "joystick.py exited. Last lines of $DEMO_DIR/joystick.out:" \
            "$(tail -n 8 "$DEMO_DIR/joystick.out")"
        code="$(curl -s -o /dev/null -w '%{http_code}' -m 2 "http://127.0.0.1:$JOY_PORT/")"
        [ "$code" = 200 ] && break
        sleep 0.1
    done
    [ "$code" = 200 ] || fail joystick "GET / on port $JOY_PORT answers $code after 5 s."
    echo "ok (pid $JOY_PID, port $JOY_PORT)"
fi

# ---------------- 3. strategist ----------------
step "strategist"
if tm has-session -t "=$SESSION" 2>/dev/null; then
    echo -n "already running, "
else
    tm new-session -d -s "$SESSION" -c "$REPO/pi/strategist" -x 200 -y 50 "$STRATEGIST_CMD" \
        || fail strategist "could not start tmux session $SESSION"
fi
code=000
for _ in $(seq 1 50); do code="$(http_code /v1/models)"; [ "$code" = 200 ] && break; sleep 0.1; done
[ "$code" = 200 ] || fail strategist "GET /v1/models answers $code, not 200."
for _ in $(seq 1 600); do strategist_ready && break; sleep 0.1; done      # Claude Code start, MCP connect
if ! strategist_ready; then
    tm has-session -t "=$SESSION" 2>/dev/null || fail strategist "the tmux session $SESSION ended (Claude Code exited)."
    fail strategist "Claude Code did not reach its input prompt in 60 s; it is probably waiting at a dialog" \
        "(trust the folder, approve the robot MCP server, log in). Last lines of its screen:" \
        "$(tm capture-pane -p -t "=$SESSION:" | grep -v '^\s*$' | tail -n 6)" \
        "$(attach_hint), answer it, Ctrl+B then D, then demo_up again."
fi
echo "ok (tmux session $SESSION, GET /v1/models 200, Claude Code at its prompt)"

# ---------------- summary ----------------
echo
echo "demo_up: OK"
echo "Pi:      $(wifi_info)"
echo "         remote base URL http://<that IP>:$HTTP_PORT (reserve that IP for that MAC on the router)"
[ "$JOYSTICK" = 1 ] && echo "Joystick: http://$(hostname).local:$JOY_PORT or http://<that IP>:$JOY_PORT (home Wi-Fi only)"
echo "Speaker: $SPEAKER"
echo "Token:   $TOKEN_FILE (the remote's bearer token; read it on the Pi, keep it out of git and chats)"
echo "Logs:    robotd console     $DEMO_DIR/robotd.out"
echo "         robotd events      $RUN_DIR/robotd.log"
echo "         controller (10 Hz) $RUN_DIR/controller.log"
echo "         car voice          $RUN_DIR/voice.log"
echo "         adapter console    $DEMO_DIR/voice_adapter.out"
[ "$JOYSTICK" = 1 ] && echo "         joystick console   $DEMO_DIR/joystick.out (its sessions: controller.log, teleop lines)"
echo "         adapter requests   $STATE/voice_adapter.log"
echo "         strategist         $(attach_hint)   (Ctrl+B then D to leave it running)"
echo "Stop:    pi/tools/demo_down.sh     Status: pi/tools/demo_status.sh"
