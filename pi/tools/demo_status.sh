#!/bin/bash
# What of the demo is running: robotd (mode, latch, camera, behavior, tags in view), the voice adapter (GET
# /v1/models), the strategist (tmux session "car", at its prompt or busy), and the Pi's Wi-Fi IP and MAC.
# Exit 0 when all three are up. Never moves the car.
#
#   pi/tools/demo_status.sh
set -u
source "$(dirname "$0")/demo_lib.sh"
up=0

pid="$(pid_of robotd)"
if st="$(robotctl status)"; then
    mapfile -t f < <(echo "$st" | jget result.mode result.latched result.behavior result.vision.frames \
        result.home_tag result.tags_visible result.vision.stalled result.vision.frame_age_ms result.vision.reopens \
        result.anchors_live)
    mode="${f[0]}" latched="${f[1]}" beh="${f[2]}" frames="${f[3]}" home="${f[4]}" vis="${f[5]}"
    stalled="${f[6]}" age="${f[7]}" reopens="${f[8]}" anchors="${f[9]}"
    note=""; alive "$pid" || note=" (not started by demo_up)"
    echo "robotd         up$note: mode $mode, latched ${latched:-no}, behavior ${beh:-none}, camera frames ${frames:-off}, home is tag $home"
    if [ "$stalled" = 1 ]; then
        echo "               CAMERA STALLED: no new frame for ${age} ms, ${reopens} reopens tried (robotd.log camera_stall)"
    fi
    echo "               live anchors: $([ "$anchors" = True ] || [ "$anchors" = true ] && echo on || echo off) (pi/config/pose_filter.yaml)"
    echo "               tags in view: $vis"
    echo "               run folder $(echo "$st" | jget result.run_dir)"
    [ "$mode" = REMOTE ] && [ -z "$latched" ] && up=$((up + 1))
elif alive "$pid"; then
    echo "robotd         pid $pid runs but does not answer on $STATE/robotd.sock (starting, or stuck: $DEMO_DIR/robotd.out)"
else
    echo "robotd         down"
fi

pid="$(pid_of adapter)"
code="$(http_code /v1/models)"
case "$code" in
    200) echo "voice adapter  up (pid ${pid:-?}), GET /v1/models 200"; up=$((up + 1)) ;;
    503) echo "voice adapter  up (pid ${pid:-?}), GET /v1/models 503: no strategist session" ;;
    000) if alive "$pid"; then echo "voice adapter  pid $pid runs but port $HTTP_PORT does not answer"; else echo "voice adapter  down"; fi ;;
    *) echo "voice adapter  GET /v1/models answers $code" ;;
esac

if tm has-session -t "=$SESSION" 2>/dev/null; then
    if strategist_ready; then state="at its prompt"; else state="busy or at a dialog: $(attach_hint)"; fi
    echo "strategist     up, tmux session $SESSION, $state"
    up=$((up + 1))
else
    echo "strategist     down"
fi

pid="$(pid_of joystick)"
if alive "$pid"; then
    code="$(curl -s -o /dev/null -w '%{http_code}' -m 2 "http://127.0.0.1:$JOY_PORT/")"
    echo "joystick       up (pid $pid), port $JOY_PORT answers $code (demo_up --joystick)"
fi

echo "Pi             $(wifi_info)"
[ "$up" -eq 3 ]
