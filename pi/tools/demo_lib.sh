# Shared by demo_up.sh, demo_status.sh and demo_down.sh. Sourced, not run.
#
# Everything has a default for the real demo. The DEMO_* variables exist so pi/tools/test_demo.sh can run the
# scripts against the fake ESP32 in a temporary folder, on another HTTP port and tmux server, never touching
# /dev/ttyAMA0, ~/robot_state or the session "car".

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PY="${DEMO_PY:-$HOME/venvs/robot/bin/python}"            # robot venv: the voice adapter
SERIAL="${DEMO_SERIAL:-/dev/ttyAMA0}"
CAMERA="${DEMO_CAMERA:-camera}"                           # robotd --camera: the camera, a device, or a JPEG folder
STATE="${DEMO_STATE_DIR:-$HOME/robot_state}"
RUNS="${DEMO_RUNS_DIR:-$HOME/runs}"
HTTP_PORT="${DEMO_HTTP_PORT:-8080}"
JOY_PORT="${DEMO_JOY_PORT:-8092}"                       # the phone joystick (demo_up --joystick)
SESSION="${DEMO_SESSION:-car}"
TMUX_SOCKET="${DEMO_TMUX_SOCKET:-}"
SPEAKER_ARGS="${DEMO_SPEAKER_ARGS:-}"                     # speaker_volume.py extras (tests: a fake card list, amixer)
MODEL="${DEMO_MODEL:-claude-opus-5-5}"
CLAUDE="$(command -v claude || echo "$HOME/.local/bin/claude")"
STRATEGIST_CMD="${DEMO_STRATEGIST_CMD:-$CLAUDE --model $MODEL}"
DEMO_DIR="$STATE/demo"                                    # console output and pid files of what demo_up started
TOKEN_FILE="$STATE/voice_token"
URL="http://127.0.0.1:$HTTP_PORT"

tm() { if [ -n "$TMUX_SOCKET" ]; then tmux -L "$TMUX_SOCKET" "$@"; else tmux "$@"; fi; }
attach_hint() { if [ -n "$TMUX_SOCKET" ]; then echo "tmux -L $TMUX_SOCKET attach -t $SESSION"; else echo "tmux attach -t $SESSION"; fi; }
alive() { [ -n "${1:-}" ] && kill -0 "$1" 2>/dev/null; }
pid_of() { cat "$DEMO_DIR/$1.pid" 2>/dev/null; }      # robotd, adapter or joystick, as demo_up recorded it

# One op on robotd's control socket; prints the JSON reply. Exit status 0 only when robotd answered ok.
robotctl() { python3 "$REPO/pi/tools/robotctl.py" --state-dir "$STATE" "$@" 2>/dev/null; }

# Reads a JSON reply on stdin and prints one field per name (dotted paths), "" when missing.
jget() { python3 -c 'import json,sys
try:
    d = json.load(sys.stdin)
except ValueError:
    d = {}
for path in sys.argv[1:]:
    v = d
    for k in path.split("."):
        v = v.get(k) if isinstance(v, dict) else None
    print("" if v is None else (json.dumps(v) if isinstance(v, (dict, list)) else v))' "$@"; }

# HTTP status of an authorized GET. The token goes to curl on stdin, never on a command line or in output.
http_code() {
    local path="$1"
    if [ ! -r "$TOKEN_FILE" ]; then echo 000; return; fi
    printf 'header = "Authorization: Bearer %s"\n' "$(tr -d '\n' < "$TOKEN_FILE")" |
        curl -s -o /dev/null -w '%{http_code}' -m 3 -K - "$URL$path"
}

# The Wi-Fi interface, its IPv4 address and its MAC.
wifi_info() {
    local ifc ip mac kind
    for d in /sys/class/net/*; do [ -d "$d/wireless" ] && { ifc="$(basename "$d")"; break; }; done
    if [ -z "${ifc:-}" ]; then echo "no Wi-Fi interface found"; return; fi
    ip="$(ip -4 -o addr show dev "$ifc" 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)"
    mac="$(cat "/sys/class/net/$ifc/address")"
    case "$(cat "/sys/class/net/$ifc/addr_assign_type" 2>/dev/null)" in
        0) kind="the card's own address" ;;
        *) kind="NOT the card's own address (randomized or set by NetworkManager): a reservation may not hold" ;;
    esac
    echo "IP ${ip:-none} on $ifc, MAC $mac ($kind)"
}

# The strategist's pane shows Claude Code's input prompt (not a trust or MCP approval dialog).
strategist_ready() { tm capture-pane -p -t "=$SESSION:" 2>/dev/null | grep -q '^❯'; }
