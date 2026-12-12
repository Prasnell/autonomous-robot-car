"""Voice remote status labels (docs/voice-api.md, Status labels): every label the handheld remote can show, in one place.

GET /v1/runs/<id> carries `activity` ({actor, label}, while running) and `result` ({label, reason}, once final).
The MCP tool layer and robotd set them from these tables, keyed by tool or behaviour; the model never writes a label
and nothing here depends on which LLM runs the strategist.

Label rules (checked by pi/test_run_labels.py): uppercase, at most 12 characters, only letters, digits, space,
apostrophe and hyphen.
"""

import re

LABEL_RE = re.compile(r"^[A-Z0-9 '-]{1,12}$")

# every label, by name
THINKING = "THINKING"
DRIVING, GOING_HOME, SEARCHING, LOOKING, DOCKING = "DRIVING", "GOING HOME", "SEARCHING", "LOOKING", "DOCKING"
SCANNING, PICKING_UP, PUTTING_AWAY, HANDING_OVER, TUCKING = (
    "SCANNING", "PICKING UP", "PUTTING AWAY", "HANDING OVER", "TUCKING")
ARRIVED, HOME, FOUND_IT, GOT_IT, PUT_AWAY, HANDED_OVER, DONE = (
    "ARRIVED", "HOME", "FOUND IT", "GOT IT", "PUT AWAY", "HANDED OVER", "DONE")
STOPPED, SAFETY_STOP = "STOPPED", "SAFETY STOP"

# failure reason code -> label
REASON_LABEL = {
    "path_blocked": "PATH BLOCKED",
    "not_found": "NOT FOUND",
    "cant_reach": "CAN'T REACH",
    "missed": "MISSED IT",
    "dropped": "DROPPED IT",
    "lost": "LOST",
    "other": "CAN'T DO IT",
    "user_stop": STOPPED,
    "safety_stop": SAFETY_STOP,
}

ACTIVITY_LABELS = (THINKING, DRIVING, GOING_HOME, SEARCHING, LOOKING, DOCKING, SCANNING, PICKING_UP, PUTTING_AWAY,
                   HANDING_OVER, TUCKING)
RESULT_LABELS = (ARRIVED, HOME, FOUND_IT, GOT_IT, PUT_AWAY, HANDED_OVER, DONE) + tuple(REASON_LABEL.values())
ALL_LABELS = ACTIVITY_LABELS + RESULT_LABELS

# The activity table: tool -> (actor, label shown while it runs, label when it finished well and was the run's last).
# drive / turn / arc / follow_path: the person's direct moves, DRIVING (Prasad, 2026-12-01).
# The arm rows wait for the 3.0 arm tools; they work as soon as a tool of that name reaches the MCP server.
TOOL_ACTIVITY = {
    "go_to_landmark": ("car", DRIVING, ARRIVED),
    "follow_path": ("car", DRIVING, ARRIVED),
    "drive": ("car", DRIVING, DONE),
    "turn": ("car", DRIVING, DONE),
    "arc": ("car", DRIVING, DONE),
    "go_home": ("car", GOING_HOME, HOME),
    "scan_360": ("car", SEARCHING, DONE),
    "find_ball": ("car", SEARCHING, FOUND_IT),      # robotd's phase refines it (BEHAVIOUR_ACTIVITY)
    "capture_image": ("car", LOOKING, DONE),
    "approach_object": ("car", DOCKING, FOUND_IT),
    "dock": ("car", DOCKING, FOUND_IT),             # not_available until stage 09
    "scan_scene": ("arm", SCANNING, DONE),
    "pick": ("arm", PICKING_UP, GOT_IT),
    "place": ("arm", PUTTING_AWAY, PUT_AWAY),
    "handover": ("arm", HANDING_OVER, HANDED_OVER),
    "stow": ("arm", TUCKING, DONE),
}
# tools that leave the activity at THINKING (and never count as motion for the result)
NON_MOTION_TOOLS = ("get_status", "get_world_state", "list_landmarks", "stop", "speak", "complete_run")
# capture_image looks but does not move: it shows LOOKING, and a run with only looks ends DONE
NOT_MOTION_FOR_RESULT = ("capture_image",)

# robotd behaviour phases ("<behaviour>.<phase>", the status of op behavior) that refine a running tool's row
BEHAVIOUR_ACTIVITY = {
    "find_ball.drive": ("car", DRIVING),
    "find_ball.search": ("car", SEARCHING),
    "find_ball.dock": ("car", DOCKING),
}

# A tool's outcome why / kind / error code -> failure reason. Anything not listed is "other".
FAILURE_REASON = {
    # something in the way
    "tier0": "path_blocked", "obstacle": "path_blocked", "blocked": "path_blocked", "dead_end": "path_blocked",
    "back_limit": "path_blocked", "pivot_blocked": "path_blocked", "path_blocked": "path_blocked",
    "not_safe_to_move": "path_blocked",
    # no target
    "not_found": "not_found", "no_target_in_view": "not_found", "unknown_landmark": "not_found",
    "face_tag_not_seen": "not_found",       # go_to_landmark at a landmark face: its tag not seen at V (2026-12-07)
    # could not get there
    "no_progress": "cant_reach", "viewpoint_error": "cant_reach", "bearing_error": "cant_reach",
    "no_face": "cant_reach", "stall": "cant_reach", "stuck": "cant_reach", "too_far": "cant_reach",
    "bad_path": "cant_reach", "cant_reach": "cant_reach", "out_of_reach": "cant_reach",
    # got there but off the object
    "dock_gap_outside_target": "missed", "missed": "missed",
    # arm (3.0)
    "dropped": "dropped",
    # lost the way or the target
    "lost": "lost", "tag_lost": "lost", "lost_route": "lost", "off_path": "lost",
    # motion latched off by robotd (esp32_silent, watchdog, failsafe, ESP32 reset, serial lost; 2026-12-06: was
    # PATH BLOCKED through not_safe_to_move, run 20261206-090300-demo's "Go home." with the ESP32 off)
    "motion_latched": "safety_stop", "latched": "safety_stop",
    # moved by hand and no tag found looking round (robotd look_round)
    "no_tag_found": "not_found",
}

SUCCESS_WHYS = {"arrived", "too_close", "done", "docked", "ok"}
TIER0_WHYS = {"tier0"}


def activity_for(tool, behaviour=None, phase=None):
    """{actor, label} for a tool now running (None: THINKING), refined by robotd's running behaviour phase."""
    if behaviour and phase and tool == behaviour and f"{behaviour}.{phase}" in BEHAVIOUR_ACTIVITY:
        actor, label = BEHAVIOUR_ACTIVITY[f"{behaviour}.{phase}"]
        return {"actor": actor, "label": label}
    row = TOOL_ACTIVITY.get(tool)
    if row is None:
        return {"actor": "robot", "label": THINKING}
    return {"actor": row[0], "label": row[1]}


def outcome_of(result):
    """The few fields of a tool result the labels need, from {"ok": .., "result"|"error": ..}: ok, error, why,
    kind, arrived, complete. Strings cut to 64 characters."""
    out = {"ok": bool(result.get("ok"))}
    if not out["ok"]:
        out["error"] = str(result.get("error") or "error")[:64]
        return out
    res = result.get("result")
    if isinstance(res, dict):
        for k in ("why", "kind"):
            if isinstance(res.get(k), str):
                out[k] = res[k][:64]
        for k in ("arrived", "complete"):
            if isinstance(res.get(k), bool):
                out[k] = res[k]
    return out


def code_of(outcome):
    """The raw code of an outcome: the refusal's error, the behaviour's why, or the EVT kind in lower case."""
    if not outcome.get("ok"):
        return outcome.get("error") or "error"
    if outcome.get("why"):
        return outcome["why"]
    if outcome.get("kind"):
        return outcome["kind"].lower()
    return None


def succeeded(outcome):
    if not outcome.get("ok"):
        return False
    if "arrived" in outcome:
        return outcome["arrived"]
    if "kind" in outcome and "why" not in outcome:
        return outcome["kind"] == "DONE"
    why = outcome.get("why")
    if why is None:
        return outcome.get("complete", True)
    return why in SUCCESS_WHYS


def ended_on_tier0(outcome):
    """The move itself failed because of Tier 0 (why tier0, or EVT kind TIER0). A move that met Tier 0 but still
    returned success (a dock or approach that ended on it within range) is a success, not a safety stop."""
    return (bool(outcome.get("ok")) and not succeeded(outcome)
            and (outcome.get("why") in TIER0_WHYS or outcome.get("kind") == "TIER0"))


def failed_result(outcome):
    """{label, reason} for a move that did not end well: safety_stop on a Tier 0 failure, else its failure reason."""
    if ended_on_tier0(outcome):
        return {"label": SAFETY_STOP, "reason": "safety_stop"}
    reason = failure_reason(code_of(outcome))
    return {"label": REASON_LABEL[reason], "reason": reason}


def failure_reason(code):
    return FAILURE_REASON.get(code, "other")


def result_for(status, finished, latched=False):
    """{label, reason} for a final run. status: completed, failed or interrupted. finished: the run's finished tool
    calls, oldest first, each {"tool", "outcome"} (activity-table tools only). latched: robotd latched motion off
    during the run. Interrupted runs come from POST /stop (user_stop) or a mid-run latch (safety_stop)."""
    if status == "interrupted":
        return ({"label": SAFETY_STOP, "reason": "safety_stop"} if latched
                else {"label": STOPPED, "reason": "user_stop"})
    if latched:
        return {"label": SAFETY_STOP, "reason": "safety_stop"}
    moves = [f for f in finished if f["tool"] in TOOL_ACTIVITY and f["tool"] not in NOT_MOTION_FOR_RESULT]
    last = moves[-1] if moves else None
    if last is not None and not succeeded(last["outcome"]):
        return failed_result(last["outcome"])           # completed or failed: the last move's own failure
    if status == "completed":
        return {"label": TOOL_ACTIVITY[last["tool"]][2] if last else DONE, "reason": None}
    acts = [f for f in finished if f["tool"] in TOOL_ACTIVITY]
    failing = next((f for f in reversed(acts) if not succeeded(f["outcome"])), None)
    return failed_result(failing["outcome"]) if failing else {"label": REASON_LABEL["other"], "reason": "other"}
