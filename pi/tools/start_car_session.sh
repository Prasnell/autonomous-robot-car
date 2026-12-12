#!/bin/bash
# Start the robot's strategist: Claude Code in pi/strategist (its own CLAUDE.md, the robot MCP server, robot tools
# only), in a tmux session named "car". This is NOT the development session: voice tasks are typed into "car" only.
#
#   pi/tools/start_car_session.sh        then: tmux attach -t car   (Ctrl+B then D to leave it running)
#
# robotd must be running for the tools to work (python3 pi/robotd.py --tag robotd), and the voice adapter for
# voice tasks (~/venvs/robot/bin/python pi/voice_adapter.py).
set -eu
SESSION=car
DIR="$(cd "$(dirname "$0")/../strategist" && pwd)"
CLAUDE="$(command -v claude || echo "$HOME/.local/bin/claude")"
command -v tmux >/dev/null || { echo "tmux is not installed: sudo apt install tmux"; exit 1; }
if tmux has-session -t "=$SESSION" 2>/dev/null; then
    echo "The strategist is already running. tmux attach -t $SESSION"
    exit 0
fi
tmux new-session -d -s "$SESSION" -c "$DIR" -x 200 -y 50 "$CLAUDE --model claude-opus-5-5"
echo "Strategist started in tmux session '$SESSION' ($DIR). First time: tmux attach -t $SESSION, trust the"
echo "folder and approve the robot MCP server, then Ctrl+B D to detach."
