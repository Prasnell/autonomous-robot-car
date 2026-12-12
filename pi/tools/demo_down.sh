#!/bin/bash
# Stop the demo cleanly, the car first:
#   1. STOP through robotd's control socket (ends any behavior, the joystick's teleop included)
#   1b. the joystick page, if demo_up --joystick started it (SIGTERM)
#   2. the strategist's tmux session "car" (so it sends no more tool calls)
#   3. the voice adapter (SIGTERM)
#   4. robotd (SIGTERM: it sends STOP and MODE IDLE and closes the port; up to 10 s, then SIGKILL)
#
#   pi/tools/demo_down.sh
# Exit 0 when everything stopped and robotd shut down clean.
set -u
source "$(dirname "$0")/demo_lib.sh"
rc=0

stop_pid() {   # stop_pid <name> <pid> <seconds>: SIGTERM, wait, SIGKILL as a last resort
    local name="$1" pid="$2" secs="$3"
    if ! alive "$pid"; then echo "$name: not running"; return 0; fi
    kill -TERM "$pid"
    for _ in $(seq 1 $((secs * 10))); do alive "$pid" || { echo "$name: stopped (pid $pid)"; return 0; }; sleep 0.1; done
    kill -KILL "$pid" 2>/dev/null
    echo "$name: did not stop in $secs s, killed (pid $pid)"
    return 1
}

if r="$(robotctl stop why=demo_down)"; then
    echo "car: STOP sent (acked $(echo "$r" | jget result.acked))"
else
    echo "car: robotd does not answer, no STOP sent"
fi

if alive "$(pid_of joystick)"; then
    stop_pid joystick "$(pid_of joystick)" 5 || rc=1
fi
rm -f "$DEMO_DIR/joystick.pid"

if tm has-session -t "=$SESSION" 2>/dev/null; then
    tm kill-session -t "=$SESSION" && echo "strategist: tmux session $SESSION closed"
else
    echo "strategist: not running"
fi

stop_pid "voice adapter" "$(pid_of adapter)" 5 || rc=1
rm -f "$DEMO_DIR/adapter.pid"

pid="$(pid_of robotd)"
if alive "$pid"; then
    stop_pid robotd "$pid" 10 || rc=1
    if grep -q "robotd: stopped (clean)" "$DEMO_DIR/robotd.out"; then
        echo "robotd: shut down clean (STOP, MODE IDLE sent)"
    else
        echo "robotd: NOT a clean shutdown. Last lines of $DEMO_DIR/robotd.out:"; tail -n 5 "$DEMO_DIR/robotd.out"
        rc=1
    fi
else
    echo "robotd: not running"
    robotctl ping >/dev/null && { echo "robotd: one not started by demo_up still answers on $STATE/robotd.sock; left alone"; }
fi
rm -f "$DEMO_DIR/robotd.pid" "$DEMO_DIR/robotd.args"
exit $rc
