#!/usr/bin/env python3
"""robotd: the long-running process on the Pi that owns the ESP32 link and logs a run (stage 07).

What it does today:
  - starts a run: ~/runs/<run_id>/ with meta.json (versions, git commit, ESP32 firmware from HELLO),
    bridge.log (every serial line, docs/logging.md) and robotd.log (`<t_pi> <event> key=value ...`)
  - owns the bridge (pi/robot/bridge.py): HB every 100 ms from its own thread, MODE REMOTE at start,
    STATUS every second as a health poll, a health line in robotd.log every 10 s
  - latches faults: after EVT 0 WATCHDOG, EVT 0 FAILSAFE (fw 2.4.8), an ESP32 reset (HELLO in a mode nobody asked
    for), a silent ESP32 (esp32_silent, 2026-12-06: no line for 500 ms when one was due; the speaker asks for the
    power to be cut, every 10 s while it lasts) or a lost serial port it stops commanding motion and never sends
    MODE REMOTE again by itself, so after any HELLO the ESP32 stays IDLE. A person restarts robotd.
  - reopens the serial port if it disappears, and keeps logging
  - --exercise: a bench pattern of VEL, STOP, BRAKE and GRID through the same bridge calls the local
    controller will use (stage 07 test, wheels up). Off by default: robotd alone never moves the car.
  - Ctrl+C or SIGTERM: STOP, MODE IDLE, then exit. --minutes N stops by itself after N minutes.
  - every robotd.log event can be subscribed to (Robotd.subscribe): each subscriber gets its own bounded
    queue and robotd only ever puts without waiting, so a slow subscriber loses events, never stalls robotd.
    Speech (stage 09 announcements, stage 11 speak(text)) plugs in here.

  - voice (stage 09 task, robot/voice.py): a subscriber that speaks mode changes, latched faults, Tier 0 stops,
    behavior start and finish, dock events and shutdown with Piper, on its own threads; clips saved in voice/,
    played when a USB speaker is plugged in. --voice off to silence it.

  - map and mission (stage 10, robot/worldmap.py): map.json and mission.json in the state folder (default
    ~/robot_state), reloaded at start. The home tag is the map origin; a sighting of a tag with a known pose
    corrects the ESP32's pose with POSE SET, so the ESP32's encoder pose is always the home-frame pose.
  - control socket (robot/control.py, docs/control.md): robotd.sock in the state folder, for the MCP server and
    the voice adapter: status, world state, landmarks, mission, stop, speak, debug drive and turn.
  - demo slice of stage 09 (approved 2026-10-24): with --camera, a vision loop (robot/tagloop.py) reads AprilTags at
    about 10 Hz; the newest sighting per tag is kept, and the tags in use correct the pose through the tag pose filter
    (robot/posefilter.py, 2026-10-27): full corrections from a median while the car is still, small capped blends
    while it moves, none during follow_path (dead reckoning, applied when the path ends). The heading comes from a
    tag only from a trusted still window (2026-10-31: 9 sightings agreeing within 3 deg, the tag within 2000 mm for
    the 162.6 mm tag); until then status says heading unknown and why. go_to_tag / go_to_landmark / go_home run the go_to_tag behavior
    (robot/gototag.py): VEL streamed at 10 Hz, then DOCK ON + UNTIL for stand-offs under 300 mm. Every controller
    decision is a line in controller.log. A stop op, Tier 0, STALL or TIMEOUT ends it.

Left for later stages: the rest of stage 09 (search, obstacle steering, YOLO in the loop), running as a systemd
service.

Usage:
  python3 pi/robotd.py                               # hold the link in REMOTE until Ctrl+C, no motion
  python3 pi/robotd.py --minutes 10 --exercise       # stage 07 run, wheels up, ToF clear
  python3 pi/robotd.py --port /tmp/fake_esp32 --minutes 1 --exercise   # against pi/sim/fake_esp32.py
  python3 pi/robotd.py --tag robotd                  # the long-running robot service: control socket, no motion
                                                     # until a client asks
  python3 pi/robotd.py --tag robotd --camera         # plus the vision loop: tags, pose resets, go_to_tag
  python3 pi/robotd.py --tag demo --camera --tags test   # test tag 10 plays home (anchors 11 to 13 always on)
"""

import argparse
import base64
import collections
import json
import math
import os
import queue
import signal
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402

from robot import findball  # noqa: E402
from robot import approach, car, gohome, gototag, objects, obstacles, pathfollow, posefilter, teleop, tofcal, wheels, worldmap  # noqa: E402
from robot import facedock, navigation  # noqa: E402
from robot import liftwatch  # noqa: E402
from robot import housegraph, mapping  # noqa: E402
from robot.bridge import Bridge, BridgeError  # noqa: E402
from robot.control import SOCKET_NAME, ControlServer, ToolError  # noqa: E402
from robot.protocol import DEFAULT_PORT, PROTO  # noqa: E402
from robot.runs import PiClock, git_commit, new_run  # noqa: E402
from robot.tags import CAMERA_AHEAD_MM, FACE_MOUNTS, anchors, is_target, load_config, stand_ins  # noqa: E402

STATUS_MS = 1000
HEALTH_S = 10
FILM_GRID_HZ = 5                # --film: GRID this often while a take records
FILM_MAX_S = 660                # a take whose off never came ends after this (the voice adapter fails a run at 600)
RECONNECT_S = 2.0
CONNECT_TRIES = 5
SCHEMAS = {"protocol": PROTO, "logging": 1, "meta": "meta/1", "robotd_log": 1, "map": worldmap.MAP_SCHEMA,
           "mission": worldmap.MISSION_SCHEMA, "world_state": worldmap.WORLD_SCHEMA, "control": "control/1"}
TAGS_YAML = Path(__file__).resolve().parent / "config" / "tags.yaml"

# Moves through the control socket (MCP drive / turn / arc): stricter than the protocol limits.
SPEED_CAP_MM_S = 275            # everything this week (decided 2026-10-25): the slow preset, and go_to_tag's default
DEBUG_PRESETS = {"creep": 130, "slow": 275}                 # med and fast are over this week's cap
DRIVE_MAX_MM = 1000
DRIVE_CLEAR_MM = 250            # a forward drive needs the ToF minimum (l, c, r) above this
# a pivot needs the ToF minimum at least turn_clear_mm() (docs/measurements.md, pivot clearance: past 90 degrees about
# the set's pivot point wandered 20 mm forward, with the 30 mm margin), the active wheel set's outline at use time
# (robot/car.py): 159 on set B (220 x 238 about the axle midpoint), 117 on set C (215 x 260 about the rear axle).
# TURN_CLEAR_MM is the base set's, for the tests and docs that quote it
def turn_clear_mm(ws=None):
    return round(car.pivot_clear_mm(ws))


TURN_CLEAR_MM = turn_clear_mm(wheels.BASE_SET)
ARC_RADIUS_MIN_MM, ARC_RADIUS_MAX_MM = 300, 5000             # protocol.md ARC
ARC_MARGIN_MM = 100             # an arc needs the ToF minimum above its forward reach + the ToF setback + this
ARC_MAX_S = 17.0                # the ESP32 times a command out at 20 s at most: refuse arcs longer than this
# the car's outline and pivot point follow the wheel set: robot/car.py length_mm(), half_width_mm(), pivot_ahead_mm()
TOF_FRESH_MS = 500
POSE_FILTER_YAML = None         # pi/config/pose_filter.yaml (posefilter.CONFIG) unless a test sets another
TAG_MAX_MM = 4000               # tag sightings further than this do not correct the pose (stage 08: 2.3% at 4 to 5 m)
SPEAK_MAX = 200
# go_to_tag behavior (demo slice of stage 09)
STANDOFF_MIN_MM, STANDOFF_MAX_MM = 50, 1000
LANDMARK_STANDOFF_MM = 250      # go_to_landmark default: VEL all the way, no DOCK final
SIGHTING_FRESH_MS = 500         # a behavior starts only on a sighting this recent
WATCHDOG_HELLO_MS = 500         # an unasked HELLO this soon after EVT 0 WATCHDOG (or FAILSAFE) is the ESP32's own IDLE
# 2026-12-06 (fw 2.4.8): the ESP32 went silent twice while the motors ran at full power (it was in reset, R_IN2 on
# GPIO 14). robotd cannot stop the motors then; it tells the person to. esp32_silent: no line at all from the ESP32
# for ESP32_SILENT_MS while it streams (REMOTE: TOF every 100 ms) or while a request waits that long for its reply.
ESP32_SILENT_MS = 500           # no ESP32 line this long when one was due: esp32_silent, latched, said aloud
ESP32_SILENT_REPEAT_S = 10.0    # the warning again this often while the silence lasts
ESP32_WATCH_S = 0.1             # the esp32_silent check runs this often
DOCK_FIX_MAX_GAP_MM = 250       # a home dock fix uses the dock's own gap up to this, else the standard stand-off
HEADING_SOURCE = "encoder"      # the pose filter's heading source until the first ST; from then on it follows ST hs
                                # (stage 04: "gyro" while the ESP32's IMU is healthy and IMU ON, posefilter)
VISIBLE_MS = 500                # tags in the world state's visible list
MOVED_SAY_S = 2.0               # after a set_down the speaker says it was moved only if the pose is still unanchored
                                # this long after (a car set down facing tag 10 re-anchors in about a second: no words)
LOOK_STATUS_MS = 250            # look_round: an ST this often at a stop, so the still window starts without delay
ANCHOR_WAIT_S = 6.0             # follow_path started with the heading unknown: wait this long at the end for the anchor
APPROACH_TRIES = 2              # approach-to-anchor spots offered (1.7 m, then 1.4 m) before the note says ask
ABORT_KINDS = {"TIER0": "tier0", "STALL": "stall", "TIMEOUT": "esp32_timeout"}
FACE_ARRIVE_TOL_MM = 60        # a box-face DOCK final that ended on the encoders: the ToF must see the face this close
# capture (MCP capture_image, demo2): the newest camera frame as a JPEG in the run folder's images/
CAPTURE_SETTLE_MS = 300         # a frame taken at least this long after the last move ended, so it is not blurred
CAPTURE_WAIT_MS = 1500          # how long capture waits for such a frame
CAPTURE_STALE_MS = 1000         # an older frame is still returned, marked stale
JPEG_QUALITY = 80

# scan_360 and approach_object (stage 09 Spin scan and Approach, pulled ahead for Demo 3, 2026-10-30)
SCAN_MM_S = 130                 # creep pivot, VEL only: about 42 deg/s on set A, 51 on set B (2026-10-30)
SCAN_DEG = 360                  # by the gyro (ST hg), the encoder heading when the IMU is not ready
SCAN_STOP_EARLY_DEG = 3         # the pivot coasts on after the STOP
SCAN_TIMEOUT_S = 30
SCAN_STUCK_S, SCAN_STUCK_DEG = 3.0, 5.0     # turned less than this in that long: stuck
ST_HISTORY = 600                # ST lines kept for the pose at a frame's time (a minute at 10 Hz)
POSE_AT_MAX_MS = 300            # a frame this far from every ST line gets no pose (not used by the scan)
OBJ_FRAMES = 60                 # object frames kept (6 s at 10 Hz)
OBJ_VISIBLE_MS = 500            # objects in the world state's visible list, and "in view" for approach_object
APPROACH_MEASURE_GAP_MM = 350   # the VEL stream ends here: the camera re-measures from 30 to 40 cm (CLAUDE.md), the
                                # floor it sees ends about 290 mm from the lens (lens.MIN_GROUND_MM)
APPROACH_STANDOFF_MM = 75       # front tyres to the object's near side at the end (Demo 3: 50 to 100)
APPROACH_TURN_FIRST_DEG = 20    # further off than this: one gyro TURN toward it first (fw 2.4.0 ends TURN on the gyro)
APPROACH_EXPECT_DEG = 25        # after that turn, the object within this of straight ahead
APPROACH_FIND_S = 1.5
APPROACH_LOST_MS = 1500         # YOLO misses more frames than the tag detector: the go_to_tag controller waits longer
APPROACH_SETTLE_S = 0.4
APPROACH_MEASURE_S = 1.0        # still: median over this many seconds of frames...
APPROACH_MEASURE_MIN = 3        # ...at least this many with the object
APPROACH_MEASURE_MAX_S = 3.0    # ...waiting up to this long for them (YOLO drops a near ball in most frames)
FIND_FACE_TOL_DEG = 5           # find_ball: the best sighting further off the axis than this: one pivot to face it
FIND_RESUMES = 1                # find_ball: approaches resumed after a lost one when a look sees the ball again
APPROACH_CENTRE_DEG = 2.0       # off by more: one creep TURN to centre, then measure again
APPROACH_BLIND_MAX_MM = 450     # the final on the encoders is never longer than this
APPROACH_BLOCK_TOL_MM = 100     # the ToF centre this much nearer than the object: something taller is in the way
FIND_HOLD_S = 60                # tag pose resets are held from scan_360's start through the approach_object after it
                                # (a POSE SET resets h, he and hg: mid-scan it breaks the 360 count, between the scan
                                # and the approach it moves the frame the scan's objects are in); released before any
                                # other move, or after this long
# teleop (semantic stage 3, 2026-11-11): the phone joystick. Its tuning is pi/config/teleop.yaml (read at every start)
TELEOP_LINK_MS = 500            # status shows the stick link ok while the newest stick update is this fresh
TELEOP_HEADING_MS = 300         # the heading hold uses an ST line at most this old, else it steers on the trim only
TELEOP_VEL_REPEAT_MS = 100      # a VEL goes out at least this often while moving (and at once when the command changes)
TELEOP_VEL_CHANGE_MM_S = 5      # ...by this much on either wheel
TELEOP_STATUS_MS = 100          # STATUS this often while moving and for TELEOP_STOP_WATCH_MS after a stop (the heading
TELEOP_STOP_WATCH_MS = 1000     # hold, the pose in controller.log, the stopping distance in bridge.log)
TELEOP_SEQS_KEEP = 200          # the newest command seqs whose Tier 0 / STALL / TIMEOUT EVT stops the car
# camera_frame (the joystick page's camera view): the newest frame as a small JPEG in the reply
FRAME_W_MIN, FRAME_W_MAX = 160, 640
FRAME_Q_MIN, FRAME_Q_MAX = 30, 85
FRAME_B64_MAX = 48000           # a reply line stays well under the socket's 64 KB: lower the quality until it fits
# mapping (semantic stage 4, 2026-11-12): the recorder and the panorama. Tuning in pi/config/mapping.yaml
PANO_STATUS_MS = 100            # STATUS this often while a panorama waits for the car to be still or settled
PANO_TURN_SLACK_S = 6           # a panorama TURN with no EVT after abs(deg) / 20 + this many seconds: cancelled
MAP_RTT_MS = 3000               # the page's round trip goes into wifi.jsonl while it is at most this old

# One exercise cycle, about 13 s. Each step: (name, what to send, what must come back).
EXERCISE = ("fwd", "back", "pivot_cw", "pivot_ccw", "brake", "grid")


class Robotd:
    def __init__(self, port, run_dir, run_id, clock, exercise=False, state_dir=None, max_speed=SPEED_CAP_MM_S,
                 tags_in_use=None):
        self.port, self.run_dir, self.run_id, self.clock = port, run_dir, run_id, clock
        self.tags_in_use = tags_in_use      # full or test, overrides tags.yaml in_use; None reads tags.yaml
        self.max_speed = max_speed          # go_to_tag speed cap, mm/s
        self.exercise = exercise
        self.state_dir = Path(state_dir) if state_dir else None
        self.map = self.mission = self.control = None
        self.speaker = None                 # set by main() when the voice is on
        self.pose_src = "none"              # what the ESP32 pose is anchored to: none, home_spot, tag0, tag1, tag11..13
        self.last_event = "none"            # kind of the newest EVT
        self.motion_lock = threading.Lock()
        self.exercising = False
        self.log = open(run_dir / "robotd.log", "a", buffering=1)
        self.stop = threading.Event()
        self.latched = None                 # why motion is no longer allowed, or None
        self.esp32_mode = None              # the ESP32's mode from its newest HELLO or ST
        self.esp32_silent_since = None      # t_pi the current esp32_silent began, or None
        self.watchdog_t = None              # Pi time of the newest EVT 0 WATCHDOG
        self.br = None
        self.expect_mode = None             # set just before we send MODE, so our own HELLO is not a fault
        self.cycles = 0
        self.step_failures = 0
        self.subscribers = []               # [queue.Queue] of event dicts, see subscribe()
        self.sub_lock = threading.Lock()
        self.events_dropped = 0
        self.vision = None                  # robot/tagloop.py TagLoop, with --camera
        self.cam_watch = {"since": None, "frames": 0, "last_reopen": 0.0}   # _camera_watch
        self.pihealth = None                # robot/pihealth.py Poller, started by main()
        self.sightings = {}                 # printed tag id -> newest gototag.Sighting
        self.sight_lock = threading.Lock()
        self.printed = {0: 0, 1: 1}         # map tag id -> printed tag id (tags.yaml in_use)
        self.map_of = {0: 0, 1: 1}
        self.tag_info = {}
        try:                                # pi/config/pose_filter.yaml: live anchors and the anchor guard
            self.pf_cfg, self.pf_cfg_error = posefilter.load_config(POSE_FILTER_YAML), None
        except ValueError as e:             # a bad file: the defaults (anchors off), logged at start
            self.pf_cfg, self.pf_cfg_error = dict(posefilter.DEFAULTS), str(e)
        self.posefilter = posefilter.TagPoseFilter(HEADING_SOURCE, guard=self.pf_cfg)
        self.pose_setter = posefilter.PoseSetter()          # the wheel set's half-track, read at each set
        # lift watch (2026-12-06, robot/liftwatch.py): picked up and set down while nothing drives the car
        self.liftwatch = liftwatch.LiftWatch(self.pf_cfg) if self.pf_cfg["lift_watch"] else None
        self.moved = False                  # set_down since the pose was last anchored: look round before the next
                                            # request that needs the pose (_look_round_first)
        self.set_down_n = 0                 # set_downs so far (the spoken line belongs to the newest)
        self.anchor_tag_ids = set()         # tags.yaml role anchor (open_state)
        self.last_set_t = -1                # t_pi of the last POSE SET (an ST older than this is from before it)
        self.last_filtered = {}             # map tag id -> t_pi of the last sighting handed to the pose filter
        self.anchor_wait_why = None         # the newest anchor_wait reason logged (one anchor_wait line per change)
        self.anchor_tries = 0               # follow_paths started with the heading unknown since the last anchor
        self.beh = None                     # the running behavior: {name, seqs, abort, cancel}
        self.beh_lock = threading.Lock()
        self.clog = None                    # controller.log
        self.motion_end_t = 0               # t_pi when the last move or behavior ended (capture waits past it)
        self.captures = 0
        self.tier0_count = 0                # every EVT TIER0 since start (a behaviour reports its own difference)
        self.st_hist = collections.deque(maxlen=ST_HISTORY)    # (t_pi, x, y, h) per ST line, for pose_at
        self.obj_frames = collections.deque(maxlen=OBJ_FRAMES)  # (t_pi, [robot.vision.Obj]) per frame (--yolo)
        self.obj_lock = threading.Lock()
        self.scan_live = None               # objects.Scan while scan_360 runs
        self.last_scan = None               # the last scan_360's objects, for approach_object
        self.scans = 0
        self.save_frames = False            # --save-frames: the vision loop saves frames during the two behaviours
        self.save_reasons = set()           # why frames are being saved now ("scan_360", "approach_object", "film")
        self.film = False                   # --film: save frames for the whole of every voice run, GRID at 5 Hz
        self.film_takes = {}                # voice run_id -> take info, while the run is active
        self.film_lock = threading.Lock()
        self.film_grids = 0                 # GRIDs the film thread asked for
        self.find_hold = False              # the tag pose filter held for scan_360 / approach_object
        self.find_hold_until = None         # monotonic time the hold left by a scan runs out
        self.ball_watch = None              # find_ball's findball.Watch while it drives to the landmark
        self._viz = None
        self.tp = None                      # the teleop session (the phone joystick), or the last one ended
        self.tp_lock = threading.Lock()
        self.tp_n = 0
        self.last_tier0 = None              # {t_pi, seq, why, min, center, t0} of the newest EVT TIER0
        self.frame_lock = threading.Lock()
        self.frame_cache = None             # (t_pi, width, quality, reply) of the newest camera_frame
        self.maps_dir = None                # set by main(): where mapping sessions go (~/maps)
        self.graph_cache = None             # (mtime, brief) of the state folder's house_graph.json
        self.mapping = None                 # the mapping session's mapping.Recorder while one runs
        self.map_thread = None
        self.map_lock = threading.Lock()
        self.map_last = None                # the last finished session's report, for the page
        self.wifi_path = mapping.WIRELESS
        self.home_fix_t = None              # Pi ms of the newest POSE SET from the home tag (or pose_home)
        self.page_rtt = None                # (rtt_ms, Pi ms) the joystick page reported last

    # ---------------- logging ----------------
    def subscribe(self, maxsize=100):
        """A queue that receives every event as {"t_pi": ms, "event": name, key: value, ...}.
        The subscriber reads it from its own thread. robotd never waits on it: when the queue is full,
        new events for that subscriber are dropped (counted in events_dropped)."""
        q = queue.Queue(maxsize)
        with self.sub_lock:
            self.subscribers.append(q)
        return q

    def unsubscribe(self, q):
        with self.sub_lock:
            if q in self.subscribers:
                self.subscribers.remove(q)

    def event(self, _event, **kw):
        t = self.clock.ms()
        self.log.write(f"{t} {_event}" + "".join(f' {k}="{v}"' if isinstance(v, str) and " " in v else f" {k}={v}"
                                                for k, v in kw.items()) + "\n")
        with self.sub_lock:
            subs = list(self.subscribers)
        for q in subs:
            try:
                q.put_nowait({"t_pi": t, "event": _event, **kw})
            except queue.Full:
                self.events_dropped += 1

    def latch(self, why, **kw):
        if self.latched is None:
            self.latched = why
            self.event("latched", why=why, **kw)
            print(f"robotd: motion latched off ({why}). Restart robotd to drive again.", flush=True)

    # ---------------- lift watch (2026-12-06) ----------------
    def _driving(self):
        """Something drives the car (or may: an op holds the motion lock from its checks to its end)."""
        return self.exercising or self.motion_lock.locked() or self.beh is not None

    def _on_lift(self, e):
        """A liftwatch event, from the reader thread. set_down: the pose is unanchored exactly as after an ESP32 reset;
        the next request that needs the pose looks round first (_look_round_first)."""
        e = dict(e)
        name = e.pop("event")
        self.event(name, **e)
        if name != "set_down":
            return
        self.pose_src = "none"
        self.posefilter.unanchor()
        self.pose_setter.reset()
        self._find_release("picked_up")     # a scan's kept hold is about the place the car left; unanchored first,
                                            # so the release applies nothing (after_path_unanchored) and never waits
        self.event("pose_unanchored", why="picked_up")
        self.moved = True
        self.set_down_n += 1
        if e.get("why") == "still":
            n = self.set_down_n
            t = threading.Timer(MOVED_SAY_S, self._moved_say, args=(n,))
            t.daemon = True
            t.start()

    def _moved_say(self, n):
        """Once per set_down, and only if the pose is still unanchored MOVED_SAY_S after it (a car set down facing the
        home tag anchors on its own at once). The voice caps it in quiet hours like every sound."""
        if n == self.set_down_n and self.moved and self.pose_src == "none" and not self.stop.is_set():
            self.event("moved", say=1)

    def _needs_look(self):
        if self.moved and self.pose_src != "none":     # anchored since (a tag in view, pose_home, a dock)
            self.moved = False
        return self.moved and self.pose_src == "none"

    def _look_round_first(self, op):
        """After a set_down, before a request that needs the pose (go_home, go_to_landmark, find_ball, follow_path
        frame home): stop and look for a tag where the car stands, then pivot look_round_step_deg and look again,
        look_round_steps stops in all, each waiting up to look_round_wait_s for the still window to anchor
        (robot/posefilter.py). None when nothing is needed; a result dict once anchored; ToolError no_tag_found (or
        the motion's own failure) otherwise. TURN and DRIVE never call it."""
        if not self._needs_look():
            return None
        self._can_move(None)
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        beh = {"name": "look_round", "seqs": set(), "abort": None, "cancel": None, "standing": False}
        try:
            with self.beh_lock:
                self.beh = beh
            res = self._run_look_round(beh, op)
        finally:
            with self.beh_lock:
                self.beh = None
            self.motion_end_t = self.clock.ms()
            self.motion_lock.release()
        if res["anchored"]:
            self.moved = False
            return res
        if res["why"] == "no_tag_found":
            raise ToolError("no_tag_found", f"I was moved and could not find a tag: {res['stops']} stops, "
                            f"{res['turned_deg']} deg turned. Carry me back in view of home, or say where I am")
        raise ToolError(res["why"], f"looking round for a tag after being moved ended: {res['why']} "
                        f"({res['stops']} stops, {res['turned_deg']} deg)")

    def _run_look_round(self, beh, op):
        cfg = self.pf_cfg
        br = self._br()
        t0 = self.clock.ms()
        steps, step, preset = cfg["look_round_steps"], int(cfg["look_round_step_deg"]), cfg["look_round_preset"]
        self.event("behavior_start", name="look_round", op=op, steps=steps, step_deg=step)
        self.clog_line("look_round", "start", op=op, steps=steps, step_deg=step, preset=preset)
        stops, turned, backs, why = 0, 0.0, 0, None
        while True:
            stops += 1
            beh["standing"] = True
            self.motion_end_t = self.clock.ms()
            end, next_st = time.monotonic() + cfg["look_round_wait_s"], 0.0
            while self.pose_src == "none" and time.monotonic() < end and not self._beh_why(beh):
                if time.monotonic() >= next_st:
                    br.send("STATUS")           # a fresh ST: the still window needs one newer than the pivot
                    next_st = time.monotonic() + LOOK_STATUS_MS / 1000
                self.stop.wait(0.05)
            beh["standing"] = False
            a = self.posefilter.anchor_status or {}
            self.clog_line("look_round", "stop", n=stops, turned=round(turned), anchored=int(self.pose_src != "none"),
                           src=self.pose_src, wait_why=a.get("why"), tag=a.get("tag"))
            if self.pose_src != "none":
                why = "anchored"
                break
            why = self._beh_why(beh)
            if why:
                break
            if stops >= steps:
                why = "no_tag_found"
                break
            tof = self._tof()
            if tof is None or tof["age_ms"] > TOF_FRESH_MS:
                why = "no_tof"
                break
            # the ESP32's Tier 0 for this TURN + spin_tof_margin_mm (gohome.pivot_tier0_mm), on all 8 columns
            thr = max(round(self._pivot_ctl().pivot_t0(preset)), turn_clear_mm())
            near = min(tof["l"], tof["c"], tof["r"])
            if stops == 1:
                first_tof = tof
            if near < thr:                      # never pivot into Tier 0: back up just enough first (ESP32 cap)
                if backs >= cfg["look_round_backs_max"]:
                    why = "pivot_blocked"
                    break
                mm = max(10, min(gohome.BACK_CAP_MM, int(gohome.pivot_back_mm(thr, near))))
                backs += 1
                self.clog_line("look_round", "back", back=mm, back_why="pivot_clear", tof_min=near, t0_pivot=thr)
                _, w = self._beh_move(beh, f"DRIVE {-mm} creep", 6)
                self.motion_end_t = self.clock.ms()
                if w:
                    why = "tier0" if w == "blocked" else w
                    break
                self.stop.wait(0.3)
                tof = self._tof()
                if tof is None or min(tof["l"], tof["c"], tof["r"]) < thr:
                    why = "pivot_blocked"
                    break
            if stops == 1:
                # leaving a dock or a wall: the whole look turns toward the side whose columns read farther (it
                # covers the circle either way)
                side = gohome.far_side(tof, gohome.load(), near_tof=first_tof)
                if side:
                    step = side * abs(step)
                    self.clog_line("look_round", "side", side="left" if side > 0 else "right", l=tof["l"],
                                   r=tof["r"])
            e, w = self._beh_move(beh, f"TURN {step} {preset}", abs(step) / 20 + 6, cap_ok=True)
            self.motion_end_t = self.clock.ms()
            if e and "deg" in e:
                turned += abs(float(e["deg"]))
            if w and w != "esp32_timeout":
                why = "tier0" if w == "blocked" else w
                break
        anchored = why == "anchored"
        res = {"anchored": anchored, "why": why, "stops": stops, "turned_deg": round(turned), "backs": backs,
               "src": self.pose_src, "elapsed_ms": self.clock.ms() - t0}
        self.clog_line("look_round", "end", **res)
        self.event("behavior_end", name="look_round", result="done" if anchored else why, stops=stops,
                   turned=round(turned))
        return res

    # ---------------- bridge ----------------
    def on_line(self, t, line, m):
        if m is None:
            return
        if m["type"] == "EVT":
            self.last_event = m["kind"]
            if m["seq"] and m["kind"] in ABORT_KINDS:
                with self.beh_lock:
                    beh = self.beh
                    # a TURN whose wheel travel cap (EVT TIMEOUT) the caller carries on from (_gh_turn, look_round)
                    # does not end the behaviour (run 20261208-090000-demo: go_to_landmark piano ended on one)
                    hit = (beh is not None and m["seq"] in beh["seqs"] and not beh["abort"]
                           and not (m["kind"] == "TIMEOUT" and m["seq"] in beh.get("cap_ok", ())))
                    if hit:
                        beh["abort"] = ABORT_KINDS[m["kind"]]
                if hit:                         # from the reader thread, so no VEL can follow it
                    try:
                        self.br.send("STOP")
                    except BridgeError:
                        pass
        if m["type"] in ("ST", "HELLO"):
            self.esp32_mode = m.get("mode", self.esp32_mode)
        if self.liftwatch is not None and m["type"] in ("ST", "TOF"):
            fn = self.liftwatch.st if m["type"] == "ST" else self.liftwatch.tof
            for e in fn(t, m, self._driving()):
                self._on_lift(e)
        if m["type"] == "ST":
            if "x" in m and "h" in m:
                with self.obj_lock:
                    self.st_hist.append((t, float(m["x"]), float(m.get("y", 0)), float(m["h"])))
            src = "gyro" if m.get("hs") == "gyro" else "encoder"
            if src != self.posefilter.heading_source:   # IMU healthy and ON on the ESP32: the gyro holds heading
                self.posefilter.heading_source = src
                self.event("heading_source", src=src, imu=m.get("imu", "none"), imuon=m.get("imuon", 0))
        if m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "IMU":
            # stage 04: the ESP32 already fell back to (or returned from) the encoder heading. Logged, never latched
            self.event("imu", ok=m.get("ok"), state=m.get("state"), why=m.get("why"), esp32_ms=m["ms"])
        elif m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "WATCHDOG":
            self.watchdog_t = t
            self.latch("watchdog", esp32_ms=m["ms"])
        elif m["type"] == "EVT" and m["seq"] == 0 and m["kind"] == "FAILSAFE":
            # fw 2.4.8: the ESP32's loop stalled and its failsafe interrupt forced the motor pins off; it now drops to
            # IDLE by itself (its HELLO follows, like the watchdog's: no reset, the pose goes on)
            self.watchdog_t = t
            self.latch("esp32_failsafe", esp32_ms=m["ms"], stall_ms=m.get("stall", 0))
        elif m["type"] == "EVT" and m["kind"] == "TIER0":
            self.last_tier0 = {"t_pi": t, "seq": m["seq"], "why": m.get("why"), "min": m.get("min"),
                               "center": m.get("center"), "t0": m.get("t0")}
            self.tier0_count += 1
            self.event("tier0", seq=m["seq"], why=m.get("why"), center=m.get("center"), dist=m.get("dist"))
        elif m["type"] == "HELLO":
            self.event("mode", mode=m["mode"], by="robotd" if m["mode"] == self.expect_mode else "esp32",
                       **{k: m[k] for k in ("rst", "boot") if k in m})        # fw 2.4.8: why the ESP32 last booted
            if m["mode"] != self.expect_mode:
                self.latch("esp32_mode_change", mode=m["mode"])
                if (m["mode"] == "IDLE" and self.watchdog_t is not None
                        and t - self.watchdog_t <= WATCHDOG_HELLO_MS):
                    # the watchdog's own IDLE (firmware setMode, right after EVT 0 WATCHDOG): no reset, the ESP32's
                    # pose and gyro heading go on, so the anchor stands
                    self.event("pose_kept", why="watchdog_idle", src=self.pose_src)
                else:
                    # an ESP32 reset: its pose and gyro heading start again from 0, so the heading is unknown again
                    self.pose_src = "none"
                    self.posefilter.unanchor()
                    self.pose_setter.reset()
                    self.event("pose_unanchored", why="esp32_reset")
                    if self.liftwatch is not None:
                        self.liftwatch.reset(t)         # its encoder counts start again from 0
            self.expect_mode = None if m["mode"] == self.expect_mode else self.expect_mode

    def _esp32_watch(self):
        """esp32_silent (2026-12-06): the ESP32 said nothing for ESP32_SILENT_MS while it should have (REMOTE streams
        TOF every 100 ms; any mode answers a request). Motion is latched off and the speaker asks for the power to be
        cut, again every ESP32_SILENT_REPEAT_S while it lasts: a silent ESP32 may be in reset or hung with the motors
        on, and nothing on the Pi can stop them. esp32_back when lines come again (the latch stays)."""
        next_say = None
        while not self.stop.wait(ESP32_WATCH_S):
            br = self.br
            if br is None or br.error or br.last_rx_t is None:
                continue
            now = self.clock.ms()
            quiet = now - br.last_rx_t
            waiting = br.waiting_since_rx_ms()
            silent = quiet > ESP32_SILENT_MS and (self.esp32_mode == "REMOTE" or waiting > ESP32_SILENT_MS)
            mono = time.monotonic()
            if silent and self.esp32_silent_since is None:
                self.esp32_silent_since = br.last_rx_t
                self.event("esp32_silent", quiet_ms=quiet, waiting_ms=waiting, esp32_mode=self.esp32_mode or "none")
                print(f"robotd: the ESP32 has said nothing for {quiet} ms. Cut the power if the motors run.", flush=True)
                self.latch("esp32_silent", quiet_ms=quiet)
                next_say = mono + ESP32_SILENT_REPEAT_S
            elif silent and mono >= next_say:
                self.event("esp32_silent", quiet_ms=quiet, waiting_ms=waiting, esp32_mode=self.esp32_mode or "none",
                           again=1)
                next_say = mono + ESP32_SILENT_REPEAT_S
            elif not silent and self.esp32_silent_since is not None and quiet <= ESP32_SILENT_MS:
                self.event("esp32_back", silent_ms=br.last_rx_t - self.esp32_silent_since)
                self.esp32_silent_since = None

    def open_bridge(self):
        self.br = Bridge(self.port, self.run_dir / "bridge.log", self.clock, on_line=self.on_line)
        self.event("serial_open", port=self.port)

    def connect(self):
        """Open the port and enter REMOTE, a few tries. Returns the HELLO entry."""
        last = None
        for i in range(CONNECT_TRIES):
            try:
                if self.br is None or self.br.error:
                    self.open_bridge()
                self.expect_mode = "REMOTE"
                return self.br.go_remote()
            except (BridgeError, OSError) as e:
                last = e
                self.event("connect_failed", attempt=i + 1, detail=str(e).replace(" ", "_")[:120])
                if self.stop.wait(RECONNECT_S):
                    break
        raise BridgeError(f"could not reach the ESP32 on {self.port}: {last}")

    def write_meta(self, hello):
        meta_path = self.run_dir / "meta.json"
        meta = json.loads(meta_path.read_text())
        meta.update({"esp32_fw": hello[2]["fw"], "esp32_proto": hello[2]["proto"], "schemas": SCHEMAS,
                     "esp32_t0lat_ms": hello[2].get("t0lat", 150), "max_speed_mm_s": self.max_speed,
                     "esp32_gyro_scale": hello[2].get("gscale", 1.0),
                     "wheels": wheels.active(), "camera_height_mm": wheels.camera_height_mm(),
                     "camera_pitch_deg": wheels.camera_pitch_deg(),
                     "tof_height_mm": wheels.tof_height_mm()})
        meta_path.write_text(json.dumps(meta, indent=2) + "\n")

    def health(self):
        s = dict(self.br.stats)
        s["unanswered"] = self.br.unanswered()
        s["watchdog"] = len(self.br.watchdog_trips)
        s["cycles"] = self.cycles
        s["step_failures"] = self.step_failures
        if self.vision:
            vs = self.vision.stats()
            s["frames_saved"], s["frames_dropped"] = vs["saved"], vs["dropped"]
        if self.film:
            s["film_takes"], s["film_grids"] = len(self.film_takes), self.film_grids
        if self.pihealth is not None:
            s.update(self.pihealth.fields())
        self.event("health", **s)
        if self.vision:
            self.event("vision", **self.vision.stats())

    def _camera_watch(self):
        """Once a second: no new camera frame for camera.STALL_MS is a stall (logged camera_stall, in status and on the
        joystick page); robotd asks the camera to reopen at most every camera.REOPEN_EVERY_S while it lasts, and logs
        camera_recovered when frames come back (run 20261113-090200-demo froze at frame 666 with error=none)."""
        src = getattr(self.vision, "source", None)
        if src is None or not hasattr(src, "stall"):
            return
        from robot import camera
        st = src.stall()
        now = time.monotonic()
        w = self.cam_watch
        if st["stalled"]:
            if w["since"] is None:
                w["since"], w["frames"] = self.clock.ms(), st["frames"]
                self.event("camera_stall", age_ms=st["age_ms"], frames=st["frames"], reopens=st["reopens"],
                           **(self.pihealth.fields() if self.pihealth is not None else {}))
                if self.pihealth is not None:
                    threading.Thread(target=self._camera_kernel, daemon=True, name="camkernel").start()
            if now - w["last_reopen"] >= camera.REOPEN_EVERY_S:
                w["last_reopen"] = now
                src.request_reopen()
                self.event("camera_reopen", n=st["reopens"] + 1, age_ms=st["age_ms"],
                           **({"error": st["error"].replace(" ", "_")} if st["error"] else {}))
        elif w["since"] is not None:
            self.event("camera_recovered", after_ms=self.clock.ms() - w["since"], reopens=st["reopens"],
                       frames=st["frames"])
            w["since"] = None

    def _camera_kernel(self):
        """After a camera stall: the kernel's USB, camera and power lines from the last few seconds (a USB reset or a
        disconnect says it is the cable or the power, not the software), one camera_kernel event each."""
        from robot import pihealth
        lines = pihealth.kernel_lines(8)
        self.event("camera_kernel", lines=len(lines), since_s=8)
        for ln in lines:
            self.event("camera_kernel", line=ln.replace(" ", "_")[:200])

    def _pi_power_change(self, old, new):
        """robot/pihealth.py: the throttle flags changed (under-voltage, frequency cap, throttling, temperature)."""
        self.event("pi_power", flags="+".join(new.get("throttle_flags") or []) or "none",
                   was="+".join(old.get("throttle_flags") or []) or "none", throttled=new.get("throttled"),
                   pi_5v=new.get("ext5v_v"), temp_c=new.get("temp_c"))

    # ---------------- exercise ----------------
    def step(self, name):
        """One exercise step. Returns True if the replies were what robot_v21 should send."""
        br = self.br
        br.note(event="step", name=name, cycle=self.cycles)
        ok, detail = False, ""
        if name == "fwd":
            last = None
            end = time.monotonic() + 3.0
            while time.monotonic() < end and not self.stop.is_set() and not self.latched:
                last = br.send("VEL 200 200 1000")
                time.sleep(0.25)
            s = br.send("STOP")
            if last is not None:
                br.wait_evt(last, 0.5)
            ok = br.wait_reply(s) and s.acked and last is not None and last.evt and last.evt["kind"] == "CANCELLED"
            detail = f"last_vel={last and last.evt and last.evt['kind']}"
        elif name in ("back", "pivot_cw", "pivot_ccw"):
            body = {"back": "VEL -150 -150 800", "pivot_cw": "VEL 200 -200 1500", "pivot_ccw": "VEL -200 200 1500"}[name]
            v = br.send(body)
            br.wait_done(v, 2.5)
            e = v.evt
            ok = v.acked and e is not None and e["kind"] == "DONE" and {
                "back": lambda: e["dist"] < 0, "pivot_cw": lambda: e["deg"] < 0, "pivot_ccw": lambda: e["deg"] > 0}[name]()
            detail = f"evt={e and e['kind']} dist={e and e['dist']} deg={e and e['deg']}"
        elif name == "brake":
            v = br.send("VEL 250 250 2000")
            self.stop.wait(1.0)
            b = br.send("BRAKE")
            br.wait_evt(v, 0.5)
            ok = br.wait_reply(b) and b.acked and v.evt and v.evt["kind"] == "CANCELLED"
            detail = f"evt={v.evt and v.evt['kind']}"
        elif name == "grid":
            g = br.send("GRID")
            br.wait_done(g, 0.5)
            ok = g.grid is not None and len(g.grid["grid"]) == 64
        self.event("step", name=name, cycle=self.cycles, ok=int(bool(ok)), **({"detail": detail} if detail else {}))
        if not ok:
            self.step_failures += 1
        self.stop.wait(0.5)                     # brake hold, so each step starts from rest
        return ok

    def exercise_loop(self):
        self.exercising = True
        self.event("behavior_start", name="exercise")
        result = "done"
        try:
            while not self.stop.is_set() and not self.latched:
                for name in EXERCISE:
                    if self.stop.is_set() or self.latched:
                        return
                    try:
                        self.step(name)
                    except BridgeError:
                        result = "link_error"
                        return
                self.cycles += 1
        finally:
            if self.latched:
                result = self.latched
            self.exercising = False
            self.event("behavior_end", name="exercise", result=result, cycles=self.cycles)

    # ---------------- map and mission ----------------
    def open_state(self):
        """Load (or create) map.json and mission.json in the state folder."""
        sizes = {}
        try:
            for t in yaml.safe_load(TAGS_YAML.read_text())["tags"]:
                if int(t["id"]) in (0, 1):
                    sizes[int(t["id"])] = (t["role"], float(t["size_mm"]))
        except (OSError, KeyError, TypeError, ValueError):
            sizes = {}
        anchor_tags = anchors(TAGS_YAML)        # pose correction only; map id = printed id (2026-11-08)
        self.map = worldmap.MapStore(self.state_dir / "map.json", sizes if len(sizes) == 2 else None,
                                     anchors={i: float(t["size_mm"]) for i, t in anchor_tags.items()})
        self.mission = worldmap.MissionStore(self.state_dir / "mission.json")
        self.printed = stand_ins(TAGS_YAML, self.tags_in_use)
        self.map_of = {p: m for m, p in self.printed.items()}
        self.map_of.update({i: i for i in anchor_tags})
        self.anchor_tag_ids = set(anchor_tags)
        self.tag_info, _ = load_config(TAGS_YAML)
        if self.mission.restarted():
            self.event("mission_nav_reset", mission=self.mission.d["mission_id"])
        m = self.mission.d
        self.event("state_loaded", dir=self.state_dir, map_version=self.map.version,
                   landmarks=len(self.map.d["landmarks"]), mission=m["mission_id"] or "none",
                   mission_status=m["status"] or "none", home_tag=self.printed[0], doorway_tag=self.printed.get(1, "none"),
                   anchors=",".join(map(str, sorted(anchor_tags))) or "none", tags_in_use=self.tags_in_use or "yaml")

    # ---------------- control socket ----------------
    OPS = ("ping", "status", "world_state", "landmarks", "landmark_add", "landmark_label", "tag_set", "tag_seen",
           "pose_home", "mission", "mission_start", "mission_update", "mission_finish", "stop", "speak", "drive",
           "turn", "arc", "go_to_tag", "go_to_landmark", "go_home", "capture", "follow_path", "scan_360",
           "approach_object", "find_ball", "film", "teleop_start", "teleop_stick", "teleop_end", "teleop_state",
           "camera_frame", "teleop_panorama", "mapping_start", "mapping_finish", "mapping_state", "activity")
    # refused with teleop_active while the phone joystick drives (stage 3: one driver at a time)
    MOTION_OPS = ("drive", "turn", "arc", "go_to_tag", "go_to_landmark", "go_home", "follow_path", "scan_360",
                  "approach_object", "find_ball")
    QUIET_OPS = ("ping", "status", "world_state", "landmarks", "mission", "capture", "teleop_stick", "teleop_state",
                 "camera_frame", "mapping_state", "activity")        # no control line in robotd.log when they succeed (teleop: controller.log)

    FIND_HOLD_KEEP = ("ping", "status", "world_state", "landmarks", "mission", "capture", "speak", "stop",
                      "approach_object", "mission_update", "film", "activity")

    def dispatch(self, op, args):
        """One control request. Every request is a line in robotd.log; errors are planner mistakes."""
        if self.find_hold and op not in self.FIND_HOLD_KEEP and self.beh is None:
            self._find_release("next_op")
        tp = self.tp
        if op not in self.OPS:
            r = {"ok": False, "error": "unknown_op", "detail": f"{op!r} is not a robotd op ({', '.join(self.OPS)})"}
        elif op in self.MOTION_OPS and tp is not None and tp["end"] is None:
            r = {"ok": False, "error": "teleop_active", "detail": (
                f"the phone joystick is driving (teleop session {tp['id']}, {self._tp_age_s(tp)} s): nothing else may "
                "move the car until it ends (End on the joystick page, or the stop op). The car did not move")}
        else:
            try:
                r = {"ok": True, "result": getattr(self, f"op_{op}")(**args)}
            except ToolError as e:
                r = {"ok": False, "error": e.code, "detail": e.detail}
            except TypeError as e:              # missing or unexpected arguments
                r = {"ok": False, "error": "bad_args", "detail": str(e).replace("op_", "")}
            except ValueError as e:
                r = {"ok": False, "error": "bad_args", "detail": str(e)}
            except BridgeError as e:
                r = {"ok": False, "error": "link_error", "detail": str(e)}
            except Exception as e:              # noqa: BLE001 - a bug or a port closing must not kill the socket
                r = {"ok": False, "error": "internal_error", "detail": f"{type(e).__name__}: {e}"[:200]}
        if op not in self.QUIET_OPS or not r["ok"]:
            self.event("control", op=op, ok=int(r["ok"]), **({} if r["ok"] else {"error": r["error"]}))
        return r

    def _br(self):
        if self.br is None or self.br.error:
            raise ToolError("link_error", "no serial link to the ESP32")
        return self.br

    def _st(self, fresh=True):
        """(age_ms, ST) with a fresh STATUS when asked, or (None, None)."""
        br = self._br()
        if fresh:
            c = br.send("STATUS")
            br.wait_done(c, 0.3)
        if br.last_st is None:
            return None, None
        return self.clock.ms() - br.last_st[0], br.last_st[1]

    def _tof(self):
        tof = self.br.last_tof if self.br else None
        if tof is None:
            return None
        return {"l": tof[1]["l"], "c": tof[1]["c"], "r": tof[1]["r"], "age_ms": self.clock.ms() - tof[0]}

    # ---------------- film (2026-11-01): frames for a whole voice run ----------------
    def _saving(self, reason, on):
        """The vision loop saves frames while any reason holds (a behaviour with --save-frames, a film take)."""
        with self.film_lock:
            (self.save_reasons.add if on else self.save_reasons.discard)(reason)
            if self.vision is not None:
                self.vision.saving = bool(self.save_reasons)

    def op_film(self, run_id, on):
        """The voice adapter brackets every voice run: on when the request arrives, off at complete_run (or stop).
        Only with --film: frames saved for the whole run and GRID asked for at about FILM_GRID_HZ. A take that never
        hears its off ends after FILM_MAX_S. Each take is one takes.jsonl line in the run folder."""
        if not self.film or self.vision is None:
            return {"film": False}
        run_id = str(run_id)[:128]
        if on:
            with self.film_lock:
                if run_id not in self.film_takes:
                    st = self.vision.stats()
                    self.film_takes[run_id] = {"t0": self.clock.ms(), "mono": time.monotonic(),
                                               "saved0": st["saved"], "dropped0": st["dropped"],
                                               "grids0": self.film_grids}
            self._saving("film", True)
            self.event("film_start", run_id=run_id)
            return {"film": True, "recording": True}
        return {"film": True, "recording": False, **(self._film_end(run_id, "complete") or {})}

    def _film_end(self, run_id, why):
        with self.film_lock:
            tk = self.film_takes.pop(run_id, None)
            left = bool(self.film_takes)
        if not left:
            self._saving("film", False)
        if tk is None:
            return None
        st = self.vision.stats()
        rec = {"run_id": run_id, "why": why, "t_start": tk["t0"], "t_end": self.clock.ms(),
               "frames_saved": st["saved"] - tk["saved0"], "frames_dropped": st["dropped"] - tk["dropped0"],
               "grids": self.film_grids - tk["grids0"]}
        with open(self.run_dir / "takes.jsonl", "a") as f:
            f.write(json.dumps(rec) + "\n")
        self.event("film_end", **{k: v for k, v in rec.items() if k != "run_id"}, run_id=run_id)
        return rec

    def film_loop(self):
        """While a take records: GRID at about FILM_GRID_HZ (bridge.log keeps every reply), except while follow_path's
        obstacle watch is asking for it itself; takes past FILM_MAX_S end."""
        period = 1.0 / FILM_GRID_HZ
        nxt = time.monotonic()
        while not self.stop.is_set():
            with self.film_lock:
                takes = dict(self.film_takes)
            for rid, tk in takes.items():
                if time.monotonic() - tk["mono"] > FILM_MAX_S:
                    self._film_end(rid, "timeout")
            beh = self.beh
            if takes and not (beh and beh.get("name") == "follow_path") and self.br and not self.br.error:
                try:
                    self.br.send("GRID")
                    self.film_grids += 1
                except BridgeError:
                    pass
            nxt += period
            self.stop.wait(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 1.0:
                nxt = time.monotonic()

    def op_ping(self):
        return {"run_id": self.run_id}

    def op_status(self):
        age, st = self._st()
        pose = None if st is None else {"x": st.get("x", 0), "y": st.get("y", 0), "h": st.get("h", 0),
                                        "age_ms": age, "src": self.pose_src, **self._heading_state()}
        return {"run_id": self.run_id, "run_dir": str(self.run_dir), "fw": self.br.hello[1]["fw"] if self.br.hello
                else None, "mode": st and st["mode"], "cmd": st and st["cmd"], "preset": st and st.get("preset"),
                "vl": st and st.get("vl"), "vr": st and st.get("vr"), "t0": st and st.get("t0"),
                "pose": pose, "tof": self._tof(), "latched": self.latched, "busy": self.motion_lock.locked()
                or self.exercising, "last_event": self.last_event, "voice": self.speaker is not None,
                "map_version": self.map.version, "mission": self.mission.d["mission_id"],
                "mission_status": self.mission.d["status"], "camera": self.vision is not None,
                "vision": self.vision.stats() if self.vision else None, "home_tag": self.printed[0],
                "behavior": self.beh and self.beh["name"], "tags_visible": self._visible_tags(),
                "objects_visible": self._visible_objects(), "teleop": self._tp_brief(),
                "anchors_live": bool(self.pf_cfg["live_anchors"]) and bool(self.anchor_tag_ids)}

    def op_activity(self):
        """What the voice remote's label needs (robot/runlabels.py), read from memory with nothing sent to the ESP32,
        so the adapter can ask once a second: the running behaviour, its phase (find_ball: drive, search, dock) and
        why motion is latched off (or null)."""
        beh = self.beh
        return {"behavior": beh and beh["name"], "phase": beh and beh.get("phase"), "latched": self.latched}

    NEED_NO_HEADING = "go_home, scan_360 and approach_object need no heading"

    def _heading_state(self, plan=None):
        """{heading: anchored | unknown, heading_note (unknown only): why, and what lets it anchor}. The heading is
        unknown until a pose_home, a client's tag_seen or a trusted still window of a tag in use sets it
        (robot/posefilter.py, Trusted heading); while unknown the x, y and h are not in the home frame.
        plan: _anchor_plan() from the world state's fresh ToF grid: the spot to drive to (robot/approach.py), or why
        there is none (2026-11-01: get closer, ask only at a real dead end)."""
        if self.pose_src != "none":
            return {"heading": "anchored"}
        if self.moved:
            return {"heading": "unknown", "moved": True, "heading_note": (
                "I was picked up and set down somewhere else, so my position is unknown. go_home, go_to_landmark, "
                "find_ball and follow_path frame home first look round for a tag where I stand (up to "
                f"{self.pf_cfg['look_round_steps']} stops of {self.pf_cfg['look_round_step_deg']} deg); turn and "
                "drive work as they are")}
        a = self.posefilter.anchor_status
        size = self.tag_info.get(self.printed.get(a["tag"] if a else 0, 0), {}).get("size_mm")
        lim = round(posefilter.anchor_max_mm(float(size) if size else None))
        name = f"tag {self.printed.get(a['tag'] if a else 0)}"
        far = a is not None and a["why"] == "too_far"
        if plan is not None and "waypoints_car" in plan:
            where = (f"{name} is {a['dist']:.0f} mm away, and its angle reads well only within {lim} mm"
                     if far else f"no anchor yet from {name} at this distance")
            note = (f"{where}. Anchor spot: {plan['camera_to_tag_mm']} mm from it, the tag in clear view "
                    f"(anchor_spot.waypoints_car, a follow_path frame=\"car\" that stops facing the tag and waits for "
                    f"the heading; try {plan['tries']} of {APPROACH_TRIES}). {self.NEED_NO_HEADING}")
            return {"heading": "unknown", "heading_note": note, "anchor_spot": plan}
        if plan is not None and (far or plan.get("none") == "tries_used"):
            why = {"hidden": "every spot near enough has an obstacle between it and the tag",
                   "no_clear_spot": "no spot near enough is reachable past the obstacles (blocked on both sides)",
                   "tries_used": f"{APPROACH_TRIES} tries at a spot near the tag gave no anchor",
                   "tag_lost": f"{name} is not in view now"}.get(plan["none"], plan["none"])
            note = (f"{name}" + (f" is {a['dist']:.0f} mm away, too far to read its angle (within {lim} mm)"
                                 if far else " gives no anchor") + f", and {why}: no anchor spot. {self.NEED_NO_HEADING}")
            return {"heading": "unknown", "heading_note": note, "anchor_spot": plan}
        if a is None:
            note = (f"no still sighting of a map tag yet: the heading is set once the car stands still with the home "
                    f"tag ({name}) in view within {lim} mm")
        elif far:
            note = (f"{name} is {a['dist']:.0f} mm away, and its angle reads well only within {lim} mm (get_world_state "
                    f"gives an anchor spot when one is reachable). {self.NEED_NO_HEADING}")
        elif a["why"] == "yaw_spread":
            note = (f"{name}'s angle readings disagree by {a['spread']:.1f} deg (at most "
                    f"{posefilter.ANCHOR_SPREAD_DEG:g}): stand still a few seconds")
        else:
            note = f"collecting still sightings of {name} ({a['n']} of {posefilter.ANCHOR_N}): stand still"
        return {"heading": "unknown", "heading_note": note}

    def _anchor_plan(self, pose, cols):
        """The approach-to-anchor spot (robot/approach.py) from the odometry pose, the home tag's fresh sighting and
        the ToF grid columns, every candidate path dry-run through follow_path's own checks."""
        a = self.posefilter.anchor_status
        if a is None and self.anchor_tries == 0:
            return None
        sg = self._sighting(self.printed[0])
        if sg is None or self.clock.ms() - sg.t_pi > VISIBLE_MS:
            return {"none": "tag_lost"}
        if a is not None and a["why"] != "too_far" and self.anchor_tries == 0:
            return None                     # near enough already: stand still, the window anchors it
        p0 = self._xyh(pose)
        obs = [obstacles.place(c, p0) for c in obstacles.clusters(cols)] if cols is not None else []

        def path_ok(wps):
            try:
                ctl = pathfollow.FollowPath(wps, p0, self.clock.ms(), vmax=self.max_speed)
            except pathfollow.PathError as e:
                return str(e)
            r = self._path_problem(ctl, p0, cols)
            return r[1] if isinstance(r, tuple) else None
        info = self.tag_info.get(self.printed[0], {})
        plan = approach.plan(p0, (sg.dist_mm, sg.bearing_deg), obs, path_ok, tries=self.anchor_tries + 1,
                             cam_h=wheels.camera_height_mm(), tag_h=float(info.get("height_mm") or
                                                                         float(info.get("size_mm", 162.6)) / 2 + 20))
        self.event("anchor_plan", tries=self.anchor_tries + 1, **({"spot": ",".join(map(str, plan["spot"])),
                   "r": plan["camera_to_tag_mm"], "spread": plan["spread_deg"],
                   "waypoints": ";".join(f"{x},{y}" for x, y in plan["waypoints_car"])} if "spot" in plan
                   else {"none": plan["none"], "hidden": plan.get("hidden"),
                         "refused": "|".join(r.replace(" ", "_")[:90] for r in plan.get("refused", []))}))
        return plan

    def _visible_tags(self):
        now = self.clock.ms()
        with self.sight_lock:
            ss = [s for s in self.sightings.values() if now - s.t_pi <= VISIBLE_MS]
        return [{"id": s.tag_id, "role": self.tag_info.get(s.tag_id, {}).get("role", "unknown"),
                 "dist_mm": round(s.dist_mm), "bearing_deg": round(s.bearing_deg, 1), "age_ms": now - s.t_pi}
                for s in sorted(ss, key=lambda s: s.dist_mm)]

    def op_world_state(self):
        s = self.op_status()
        robot = {k: s[k] for k in ("mode", "preset", "cmd", "last_event", "latched")}
        visible = [{"label": f"tag{v['id']}_{v['role']}", "bearing": v["bearing_deg"], "dist": v["dist_mm"],
                    "src": "tag", "conf": 1.0} for v in s["tags_visible"]]
        visible += [{"label": o["label"], "bearing": o["bearing_deg"], "dist": o["dist_mm"],
                     "src": f"yolo_{o['dist_src']}" if o["dist_src"] else "yolo", "conf": o["conf"]}
                    for o in s["objects_visible"]]      # --yolo: what the detector sees now
        cols = self._grid_cols()
        obs = None if cols is None else [obstacles.place(c, self._xyh(s["pose"]) if s["pose"] and
                                                         s["pose"]["src"] != "none" else None)
                                         for c in obstacles.clusters(cols)]
        if s["pose"] and s["pose"].get("heading") == "unknown":
            s["pose"].update(self._heading_state(self._anchor_plan(s["pose"], cols)))
        text = worldmap.world_state_text(self.run_id, self.clock.ms(), s["pose"], robot, s["tof"], self.mission,
                                         visible, self.map, obstacles.lines(obs) if obs is not None else
                                         ["obstacles ahead: unknown (no ToF grid)"])
        out = {"text": text, "obstacles": obs}
        if s["pose"] and s["pose"].get("anchor_spot"):
            out["anchor_spot"] = s["pose"].pop("anchor_spot")
        return out

    def _grid_cols(self):
        """The ToF grid's column minimums (GRID, rows 0 to 6), or None."""
        br = self._br()
        c = br.send("GRID")
        br.wait_done(c, 0.5)
        return obstacles.columns(c.grid["grid"]) if c.grid else None

    @staticmethod
    def _xyh(pose):
        return None if not pose else (pose["x"], pose["y"], pose["h"])

    def _obstacles(self, pose):
        """Clusters ahead from a fresh GRID (robot/obstacles.py), home-frame positions when the pose is anchored."""
        cols = self._grid_cols()
        if cols is None:
            return None
        anchored = pose and pose["src"] != "none"
        return [obstacles.place(c, self._xyh(pose) if anchored else None) for c in obstacles.clusters(cols)]

    def op_landmarks(self):
        d = self.map.snapshot()
        g = housegraph.Store(self.state_dir).load()
        semantic = [navigation.public(lm) for lm in navigation.landmarks(g)] if g else []
        return {"version": d["version"], "frame": d["frame"],
                "house_graph_version": g["version"] if g else None,
                "landmarks": semantic + d["landmarks"], "tags": d["tags"]}  # then every map.json record, as before

    def op_landmark_add(self, label, x_mm, y_mm, kind="object", conf=0.5, source="claude", **kw):
        cls = kw.pop("class", label)
        if kw:
            raise ValueError(f"unexpected arguments: {sorted(kw)}")
        lm, merged = self.map.observe(label, cls, kind, x_mm, y_mm, conf, source, self.run_id)
        self.event("map_change", version=self.map.version, landmark=lm["id"], merged=int(merged))
        return {"landmark": lm, "merged": merged, "version": self.map.version}

    def op_landmark_label(self, landmark_id, label):
        try:
            lm = self.map.label(landmark_id, label)
        except KeyError:
            raise ToolError("unknown_landmark", f"no landmark {landmark_id!r}") from None
        self.event("map_change", version=self.map.version, landmark=lm["id"], label=lm["label"])
        return {"landmark": lm, "version": self.map.version}

    def op_tag_set(self, tag_id, x_mm, y_mm, heading_deg):
        t = self.map.set_tag(tag_id, x_mm, y_mm, heading_deg)
        self.event("map_change", version=self.map.version, tag=t["id"], x=t["x_mm"], y=t["y_mm"],
                   h=t["heading_deg"])
        return {"tag": t, "version": self.map.version}

    def _pose_set(self, x, y, h, src, anchor=False, before=None, keep_carry=False, **kw):
        """anchor: h is a real home-frame heading (pose_home, a client's tag fix, the first fix), so the pose filter
        stops treating the heading as unknown (robot/posefilter.py, Anchoring). before: the pose the set replaces (the
        PoseSetter's); keep_carry: a filter delta through the PoseSetter, whose rounding carry stays."""
        br = self._br()
        x, y, h = round(x), round(y), round(worldmap.wrap_deg(h))
        tp, before = self.tp, before if before is not None else self._pose_now()
        if not keep_carry:
            self.pose_setter.reset()
        c = br.send(f"POSE SET {x} {y} {h}")
        if not br.wait_reply(c, 0.5):
            raise ToolError("link_error", "no reply to POSE SET")
        if not c.acked:
            raise ToolError("rejected", f"ESP32 refused POSE SET: {c.reply['reason']}")
        self.pose_src = src
        self.last_set_t = self.clock.ms()
        if anchor:
            self.posefilter.anchored()
        home = src in ("tag0", "home_spot")
        if home:
            self.home_fix_t = self.clock.ms()
        rec = self.mapping
        if rec is not None:
            rec.fix(self.clock.ms(), src, kw.get("why"), before, (x, y, h), home)
        if tp is not None and tp["end"] is None and before is not None:
            with tp["lock"]:                    # teleop's held heading moves with the frame, so no swerve
                tp["hshift"] += worldmap.wrap_deg(h - before[2])
        self.event("pose_reset", src=src, x=x, y=y, h=h, **kw)
        return {"x": x, "y": y, "h": h, "src": src}

    def op_tag_seen(self, tag_id, x_mm, y_mm, theta_deg, distance_mm):
        """A tag sighting from a client: the car's pose in that tag's floor frame (robot/tags.py Tag.pose). Sets the
        pose in full when the tag's map pose is known and the tag is close enough: a client's deliberate correction.
        The vision loop's own sightings go through the pose filter instead (on_tags). tag_id is the map's."""
        x = worldmap._num(x_mm, "x_mm")
        y = worldmap._num(y_mm, "y_mm")
        th = worldmap._num(theta_deg, "theta_deg", -3600, 3600)
        dist = worldmap._num(distance_mm, "distance_mm", 0)
        if dist > TAG_MAX_MM:
            self.event("tag_seen", tag=tag_id, dist=round(dist), applied=0, why="too_far")
            return {"applied": False, "why": f"too far ({dist:.0f} mm, max {TAG_MAX_MM})"}
        pose = self.map.car_pose_from_tag(int(tag_id), x, y, th)
        if pose is None:
            self.event("tag_seen", tag=tag_id, dist=round(dist), applied=0, why="tag_pose_unknown")
            return {"applied": False, "why": f"tag {tag_id} has no measured pose in the map"}
        self.event("tag_seen", tag=tag_id, dist=round(dist), raw=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f}",
                   mode="op", why="op", applied=1)
        return {"applied": True, "pose": self._pose_set(*pose, f"tag{int(tag_id)}", anchor=True, why="op")}

    def op_pose_home(self):
        """The car stands at the home spot (docked facing the home tag)."""
        return {"pose": self._pose_set(*worldmap.home_spot(), "home_spot", anchor=True)}

    def op_mission(self):
        return self.mission.snapshot()

    def op_mission_start(self, text, target=None):
        if target is not None and self.map.landmark(target) is None:
            raise ToolError("unknown_landmark", f"no landmark {target!r}")
        m = self.mission.start(text, target)
        self.event("mission", id=m["mission_id"], status="active", version=self.mission.version)
        return m

    def op_mission_update(self, **kw):
        bad = set(kw) - {"nav_state", "target", "last_action", "failure"}
        if bad:
            raise ValueError(f"unexpected arguments: {sorted(bad)}")
        if kw.get("target") is not None and self.map.landmark(kw["target"]) is None:
            raise ToolError("unknown_landmark", f"no landmark {kw['target']!r}")
        m = self.mission.update(**kw)
        self.event("mission", id=m["mission_id"], nav=m["nav_state"], version=self.mission.version)
        return m

    def op_mission_finish(self, status):
        m = self.mission.finish(status)
        self.event("mission", id=m["mission_id"], status=status, version=self.mission.version)
        return m

    def op_stop(self, why="request"):
        """STOP at once, whatever is running. Works latched and in every mode. Ends a running behavior."""
        br = self._br()
        with self.beh_lock:                     # before the STOP, so the behavior sends no VEL after it
            if self.beh and not self.beh["cancel"]:
                self.beh["cancel"] = str(why).replace(" ", "_")[:40]
            c = br.send("STOP")                 # in the lock: no teleop VEL can slip in between
        self.event("stop", why=str(why).replace(" ", "_")[:40], seq=c.seq)
        ok = br.wait_reply(c, 0.5)
        return {"seq": c.seq, "acked": bool(ok and c.acked)}

    def op_speak(self, text):
        if not isinstance(text, str) or not text.strip():
            raise ValueError("text must be non-empty")
        if len(text) > SPEAK_MAX:
            raise ValueError(f"text longer than {SPEAK_MAX} characters")
        if self.speaker is None:
            raise ToolError("not_available", "the voice is off (robotd --voice off)")
        self.event("speak", text=" ".join(text.split()))
        return {"queued": True}

    def _can_move(self, need_clear, at_least=False):
        if self.latched:
            raise ToolError("motion_latched", f"motion is latched off ({self.latched}); restart robotd")
        if self.exercising:
            raise ToolError("busy", "the bench exercise is running")
        age, st = self._st()
        if st is None or st["mode"] != "REMOTE":
            raise ToolError("wrong_mode", f"ESP32 mode is {st and st['mode']}, motion needs REMOTE")
        tof = self._tof()
        if tof is None or tof["age_ms"] > TOF_FRESH_MS:
            raise ToolError("not_safe_to_move", "no fresh ToF frame")
        near = min(tof["l"], tof["c"], tof["r"])
        if need_clear and (near < need_clear if at_least else near <= need_clear):
            raise ToolError("not_safe_to_move", f"ToF reads {near} mm ahead, need "
                            f"{'at least' if at_least else 'more than'} {need_clear}")

    def _move(self, body, timeout_s):
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        try:
            br = self._br()
            c = br.send(body)
            if not br.wait_reply(c, 0.5):
                br.send("STOP")
                raise ToolError("link_error", f"no reply to {body}; sent STOP")
            if not c.acked:
                raise ToolError("rejected", f"ESP32 refused {body}: {c.reply['reason']}")
            self.event("move", cmd=body.replace(" ", "_"), seq=c.seq)
            if not br.wait_evt(c, timeout_s):
                br.send("STOP")
                raise ToolError("link_error", f"no EVT for {body} within {timeout_s:.0f} s; sent STOP")
            e = c.evt
            return {k: e[k] for k in ("kind", "dist", "deg", "ms", "why", "center", "t0") if k in e}
        finally:
            self.motion_end_t = self.clock.ms()
            self.motion_lock.release()

    def op_drive(self, mm, preset="slow"):
        """Debug: DRIVE mm (backward at most 150) at creep or slow. Waits for the EVT."""
        mm = self._whole(mm, "mm")
        if mm == 0 or not -150 <= mm <= DRIVE_MAX_MM:
            raise ValueError(f"mm must be -150 to {DRIVE_MAX_MM}, not 0 (backward is capped at 150)")
        self._preset(preset)
        self._can_move(DRIVE_CLEAR_MM if mm > 0 else None)
        return self._move(f"DRIVE {mm} {preset}", min(25.0, abs(mm) / DEBUG_PRESETS[preset] * 2 + 3))

    @staticmethod
    def _whole(v, name):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or int(v) != v:
            raise ValueError(f"{name} must be a whole number")
        return int(v)

    @staticmethod
    def _preset(preset):
        if preset not in DEBUG_PRESETS:
            raise ValueError(f"preset must be one of {list(DEBUG_PRESETS)} (this week's speed cap is "
                             f"{SPEED_CAP_MM_S} mm/s, the slow preset)")
        return preset

    def op_turn(self, deg, preset="slow"):
        """TURN deg in place (positive is left) at creep or slow: one whole move, ramped by the ESP32. A spin in
        place is 360. Needs the ToF to read at least turn_clear_mm() ahead. Waits for the EVT."""
        deg = self._whole(deg, "deg")
        if deg == 0 or not -360 <= deg <= 360:
            raise ValueError("deg must be -360 to 360, not 0")
        self._preset(preset)
        self._can_move(turn_clear_mm(), at_least=True)
        path = abs(deg) * math.pi / 180 * wheels.half_track_mm()     # wheel path at the effective half-track
        return self._move(f"TURN {deg} {preset}", min(25.0, path / DEBUG_PRESETS[preset] * 2 + 3))

    @staticmethod
    def arc_reach_mm(radius, deg):
        """How far past the front-most point at rest the car's outline reaches forward during an ARC of radius
        through deg (either way: the outline is symmetric). The car as its bounding box, turning about a centre
        level with the rear axle (the pose model) or with the axle midpoint 20 mm forward (skid-steer wander, as in
        pi/tools/pivot_clearance.py); the larger."""
        front, rear, half = wheels.front_mm(), -car.rear_mm(), car.half_width_mm()
        corners = [(front, half), (front, -half), (rear, half), (rear, -half)]
        best = 0.0
        for p in (0.0, car.pivot_ahead_mm() + 20):
            for k in range(0, int(abs(deg)) + 1):
                a = math.radians(k)
                for x, y in corners:            # rotate about (p, radius): a left arc
                    dx, dy = x - p, y - radius
                    best = max(best, p + dx * math.cos(a) - dy * math.sin(a) - front)
        return best

    def op_arc(self, radius_mm, deg, preset="slow"):
        """ARC: a forward arc of radius_mm (300 to 5000, the car's centre line) through deg (positive is left; 360 is
        a circle) at creep or slow, one whole move. Refused unless the ToF reads clear ahead for the arc's forward
        reach plus ARC_MARGIN_MM, and unless the ESP32 can finish it inside its command timeout."""
        r = self._whole(radius_mm, "radius_mm")
        deg = self._whole(deg, "deg")
        if not ARC_RADIUS_MIN_MM <= r <= ARC_RADIUS_MAX_MM:
            raise ValueError(f"radius_mm must be {ARC_RADIUS_MIN_MM} to {ARC_RADIUS_MAX_MM} (under 300 the inner wheel "
                             "is too slow to control; for a tighter turn use turn)")
        if deg == 0 or not -360 <= deg <= 360:
            raise ValueError("deg must be -360 to 360, not 0")
        self._preset(preset)
        outer = abs(deg) * math.pi / 180 * (r + wheels.moving_half_track_mm())   # fw 2.4.6 ARC
        secs = outer / DEBUG_PRESETS[preset]
        if secs > ARC_MAX_S:
            raise ValueError(f"that arc takes about {secs:.0f} s at {preset}, over the {ARC_MAX_S:.0f} s one command can "
                             f"run; use a smaller radius" + (" or the slow preset" if preset == "creep" else ""))
        need = round(self.arc_reach_mm(r, deg) + wheels.tof_setback_mm() + ARC_MARGIN_MM)
        self._can_move(None)
        tof = self._tof()
        near = min(tof["l"], tof["c"], tof["r"])
        if near <= need:
            raise ToolError("not_safe_to_move", f"ToF reads {near} mm ahead; an arc of radius {r} through {deg} deg "
                            f"sweeps {need - wheels.tof_setback_mm() - ARC_MARGIN_MM:g} mm past the front, so it "
                            "needs more "
                            f"than {need} mm clear (sweep + {wheels.tof_setback_mm():g} mm sensor setback + "
                            f"{ARC_MARGIN_MM} mm margin)")
        return {**self._move(f"ARC {r} {deg} {preset}", min(25.0, secs * 2 + 3)), "clear_needed_mm": need,
                "tof_min_mm": near}

    # ---------------- follow_path (demo2, approach C) ----------------
    @staticmethod
    def _waypoints(waypoints):
        if not isinstance(waypoints, list) or not waypoints:
            raise ValueError("waypoints must be a list of [x_mm, y_mm] pairs")
        out = []
        for i, w in enumerate(waypoints):
            if isinstance(w, dict):
                w = [w.get("x_mm", w.get("x")), w.get("y_mm", w.get("y"))]
            if (not isinstance(w, (list, tuple)) or len(w) != 2
                    or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in w)):
                raise ValueError(f"waypoint {i + 1} must be [x_mm, y_mm]")
            out.append((float(w[0]), float(w[1])))
        return out

    def _pose_now(self):
        """(x, y, h) of the rear axle: the newest ST, advanced by the commanded VEL since it arrived."""
        st = self.br.last_st
        if st is None:
            return None
        age = (self.clock.ms() - st[0]) / 1000
        x, y, h = st[1].get("x", 0), st[1].get("y", 0), st[1].get("h", 0)
        vl, vr = getattr(self, "_cmd_v", (0, 0))
        ds, dh = (vl + vr) / 2 * age, math.degrees((vr - vl) / (2 * wheels.turn_half_track_mm(vl, vr)) * age)
        mid = math.radians(h + dh / 2)
        return x + ds * math.cos(mid), y + ds * math.sin(mid), worldmap.wrap_deg(h + dh)

    def op_follow_path(self, waypoints, frame="home"):
        """Drive one smooth curve through 1 to 5 waypoints (where the front centre passes) with streamed VEL.
        frame: home (needs an anchored pose) or car (x ahead of the front, y left, at the start)."""
        wps = self._waypoints(waypoints)
        if frame not in ("home", "car"):
            raise ValueError('frame must be "home" or "car"')
        if len(wps) > pathfollow.WAYPOINTS_MAX:
            raise ValueError(f"at most {pathfollow.WAYPOINTS_MAX} waypoints")
        self._can_move(None)
        if frame == "home":
            self._look_round_first("follow_path")
        st = self.op_status()
        pose = st["pose"]
        if pose is None:
            raise ToolError("not_safe_to_move", "no pose from the ESP32 yet")
        if frame == "home" and pose["src"] == "none":
            raise ToolError("not_safe_to_move", "the pose is not anchored yet (src=none): give the waypoints with "
                            'frame "car", or let the car see the home tag first')
        p0 = self._xyh(pose)
        home = pathfollow.to_home(p0, wps) if frame == "car" else wps
        try:
            ctl = pathfollow.FollowPath(home, p0, self.clock.ms(), vmax=self.max_speed)
        except pathfollow.PathError as e:
            raise ValueError(str(e)) from None
        tof = st["tof"]
        if ctl.pivot and min(tof["l"], tof["c"], tof["r"]) < turn_clear_mm():
            raise ToolError("not_safe_to_move", f"the path starts with a {ctl.pivot:+.0f} deg turn in place and the "
                            f"ToF reads {min(tof['l'], tof['c'], tof['r'])} mm ahead, need at least {turn_clear_mm()}")
        cols = self._grid_cols()
        clear = self._path_problem(ctl, p0, cols, raise_=True)
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        unknown = pose["src"] == "none"     # heading unknown: an approach to anchor (robot/approach.py)
        if unknown:
            self.anchor_tries += 1
        self.posefilter.hold()              # dead reckoning only while the path runs (robot/posefilter.py)
        self.event("tag_hold", why="follow_path")
        try:
            res = self._run_follow_path(ctl, home, frame, p0)
            res["obstacle_clearance_mm"] = clear
        finally:
            with self.beh_lock:
                self.beh = None
            self._cmd_v = (0, 0)
            self.motion_end_t = self.clock.ms()
            self._release_hold()
            self.motion_lock.release()
        if unknown:
            res.update(self._wait_anchor(res["arrived"]))
        return res

    def _wait_anchor(self, arrived):
        """After a follow_path that started with the heading unknown: the car stands still at the spot and the
        posefilter's still window anchors it (up to ANCHOR_WAIT_S). {heading, anchor_wait_ms, heading_note}."""
        t0 = self.clock.ms()
        end = time.monotonic() + (ANCHOR_WAIT_S if arrived else 0)
        while self.pose_src == "none" and time.monotonic() < end and not self.stop.is_set():
            self.stop.wait(0.1)
        out = {"heading": "anchored" if self.pose_src != "none" else "unknown",
               "anchor_wait_ms": self.clock.ms() - t0}
        if self.pose_src != "none":
            self.anchor_tries = 0
            self.event("approach_anchor", result="anchored", wait_ms=out["anchor_wait_ms"])
        else:
            out.update({k: v for k, v in self._heading_state().items() if k == "heading_note"})
            self.event("approach_anchor", result="unknown", wait_ms=out["anchor_wait_ms"], tries=self.anchor_tries)
        return out

    def _path_problem(self, ctl, p0, cols, raise_=False):
        """follow_path's clearance checks on a planned path (ctl) from p0 against the ToF grid columns: the obstacle
        clearances {id: mm} when it passes. A refusal raises ToolError when raise_, else returns ("refused", detail).
        One set of checks for a real follow_path and for the approach-to-anchor planner's dry runs."""
        def fail(code, detail):
            if raise_:
                raise ToolError(code, detail)
            return ("refused", detail)
        clear = {}
        if cols is not None:
            listed = [obstacles.place(c, p0) for c in obstacles.clusters(cols)]
            near = pathfollow.obstacle_clearances(ctl.pts, listed)
            clear = {k: v[0] for k, v in near.items()}
            tight = [(v[0], k, v[1], v[2]) for k, v in near.items() if v[0] < pathfollow.clear_min_mm()]
            if tight:
                d, oid, what, pt = min(tight)
                return fail("path_blocked", f"the path passes {d} mm from {oid}'s {what.split(' ', 1)[1]} "
                                f"(x={pt[0]:.0f} y={pt[1]:.0f}); keep {pathfollow.path_rule_mm():.0f} mm "
                                "(half the car's width + 100) from every obstacle's edges, and put a waypoint level "
                                "with the obstacle's near face. Nothing moved")
            # The car's body swept along the curve, not only its centre line: on a bend the side cuts inside.
            poses = pathfollow.planned_sweep(ctl, p0)
            side = pathfollow.outline_clearances(poses, listed)
            tight = [(v[0], k, v[1], v[2]) for k, v in side.items() if v[0] < pathfollow.OUTLINE_CLEAR_MM]
            if tight:
                d, oid, what, pt = min(tight)
                return fail("path_blocked", f"following that path the car's side would pass {d} mm from {oid}'s "
                                f"{what.split(' ', 1)[1]} (x={pt[0]:.0f} y={pt[1]:.0f}), need "
                                f"{pathfollow.OUTLINE_CLEAR_MM} (the body cuts inside on bends): go wider or ease the "
                                "bend. Nothing moved")
            d, pt = pathfollow.clearance(poses, obstacles.points(cols, p0))
            if d < pathfollow.OUTLINE_GUARD_MM:
                return fail("path_blocked", f"following that path the car's side would pass {d:.0f} mm from "
                                f"something the ToF sees at x={pt[0]:.0f} y={pt[1]:.0f}, need "
                                f"{pathfollow.OUTLINE_GUARD_MM} (the body cuts inside on bends): go wider or ease the "
                                "bend. Nothing moved")
            d, pt = pathfollow.centre_clearance(ctl.pts, obstacles.points(cols, p0))
            if d < pathfollow.guard_mm():
                return fail("path_blocked", f"the path passes {d:.0f} mm from something the ToF sees at "
                                f"x={pt[0]:.0f} y={pt[1]:.0f}; keep at least {pathfollow.path_rule_mm():.0f} mm "
                                "(half the car's width + 100) between the path and anything in the way, more on a bend "
                                "(the body cuts inside). Nothing moved")
        return clear

    def _release_hold(self):
        """follow_path ended (the car is stopped): the held sightings' median goes in, capped."""
        dec = self.posefilter.release()
        self.event("tag_hold_end", **dec.log_fields())
        if dec.applied and not self.stop.is_set():
            try:
                self._apply_delta(dec, f"tag{dec.tag}")
            except (ToolError, BridgeError) as e:
                self.event("tag_seen_failed", tag="held", detail=str(e).replace(" ", "_")[:120])

    def _run_follow_path(self, ctl, home, frame, p0, owner=None):
        br = self._br()
        name = "follow_path"
        t0 = self.clock.ms()
        beh = owner if owner is not None else {"name": name, "seqs": set(), "abort": None, "cancel": None}
        with self.beh_lock:
            self.beh = beh
        driven, last_pose = 0.0, p0
        self.event("behavior_start", name=name, waypoints=len(home), frame=frame, length=ctl.info["length_mm"])
        self.clog_line(name, "start", frame=frame, vmax=round(ctl.vmax), pivot=round(ctl.pivot),
                       length=ctl.info["length_mm"], min_radius=ctl.info["min_radius_mm"],
                       waypoints=";".join(f"{x:.0f},{y:.0f}" for x, y in home),
                       pose=f"{p0[0]:.0f},{p0[1]:.0f},{p0[2]:.0f}")
        self._nav(nav_state="navigating", target=None)
        why, note, moved = None, None, False
        grid_cmd, grid_tick, hits, tick = None, 0, 0, 0
        nxt = time.monotonic()
        try:
            while True:
                why = self._beh_why(beh)
                if why:
                    break
                br.send("STATUS")
                pose = self._pose_now()
                if pose is not None:
                    driven += math.dist(pose[:2], last_pose[:2])
                    last_pose = pose
                if grid_cmd is not None and grid_cmd.grid is not None and ctl.phase == "follow":
                    d, pt = pathfollow.ahead(ctl, obstacles.points(obstacles.columns(grid_cmd.grid["grid"]), pose,
                                                                   pathfollow.WATCH_RANGE_MM))
                    hits = hits + 1 if d < pathfollow.WATCH_MM else 0
                    grid_cmd = None
                    if hits >= pathfollow.WATCH_HITS:
                        why = "obstacle"
                        note = (f"the ToF sees something at x={pt[0]:.0f} y={pt[1]:.0f}, {d:.0f} mm from the path "
                                f"ahead (limit {pathfollow.WATCH_MM:.0f}): stopped before it could brush the car")
                        self.clog_line(name, "watch", dist=round(d), x=round(pt[0]), y=round(pt[1]))
                        break
                if grid_cmd is not None and tick - grid_tick > 5:
                    grid_cmd = None             # no GRID reply in half a second: ask again
                if tick % 3 == 0 and grid_cmd is None:
                    grid_cmd, grid_tick = br.send("GRID"), tick
                tick += 1
                dec = ctl.step(self.clock.ms(), pose)
                if dec.action == "vel":
                    with self.beh_lock:
                        if beh["abort"] or beh["cancel"]:
                            continue
                        c = br.send(f"VEL {dec.vl} {dec.vr} {gototag.VEL_MS}")
                        beh["seqs"].add(c.seq)
                        self._cmd_v = (dec.vl, dec.vr)
                    moved = True
                    self.clog_line(name, "tick", seq=c.seq, pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}",
                                   **dec.log_fields())
                else:
                    self.clog_line(name, "tick", **dec.log_fields())
                    why, note = dec.why, dec.note
                    break
                nxt += gototag.PERIOD_MS / 1000
                self.stop.wait(max(0.0, nxt - time.monotonic()))
        except BridgeError as e:
            why = "link_error"
            self.clog_line(name, "error", detail=str(e)[:100])
        self._cmd_v = (0, 0)
        if moved and br and not br.error:
            try:
                br.send("STOP")
            except BridgeError:
                why = "link_error"
        if why != "shutdown":
            self.stop.wait(0.4)                 # settle, and a fresh ST
            try:
                c = br.send("STATUS")
                br.wait_done(c, 0.3)
            except BridgeError:
                pass
        end = self._pose_now()
        fx, fy = pathfollow.front_of(end) if end else (None, None)
        res = {"arrived": why == "arrived", "why": why, "frame": frame,
               "waypoints_home": [[round(x), round(y)] for x, y in home],
               "end_front": None if end is None else [round(fx), round(fy)],
               "end_error_mm": None if end is None else round(math.dist((fx, fy), home[-1])),
               "pose": None if end is None else {"x": round(end[0]), "y": round(end[1]), "h": round(end[2])},
               "distance_driven_mm": round(driven),
               "length_mm": ctl.info["length_mm"], "pivot_deg": round(ctl.pivot),
               "max_speed_mm_s": round(ctl.max_v), "max_off_path_mm": round(ctl.max_xt),
               "elapsed_ms": self.clock.ms() - t0}
        if note:
            res["detail"] = note
        if why == "stopped":
            res["stopped_by"] = beh["cancel"]
        self.clog_line(name, "end", why=why, end_error=res["end_error_mm"], max_xt=res["max_off_path_mm"],
                       elapsed_ms=res["elapsed_ms"], max_v=res["max_speed_mm_s"])
        self.event("behavior_end", name=name, result="done" if why == "arrived" else why,
                   end_error=res["end_error_mm"])
        self._nav(nav_state="idle", last_action={"tool": name, "args": {"waypoints": res["waypoints_home"]},
                                                 "result": why})
        return res

    # ---------------- capture (MCP capture_image, demo2) ----------------
    def op_capture(self):
        """The newest camera frame, taken after the car settled, saved as images/<t_pi>.jpg in the run folder, with a
        short text note: tags in view and the ToF. The MCP server reads the file (the socket's lines are too short
        for a picture)."""
        if self.vision is None:
            raise ToolError("not_available", "the vision loop is off; start robotd with --camera")
        want = self.motion_end_t + CAPTURE_SETTLE_MS if self.motion_end_t else 0
        end = time.monotonic() + CAPTURE_WAIT_MS / 1000
        snap = self.vision.snapshot()
        while (snap is None or snap[0] < want) and time.monotonic() < end and not self.stop.is_set():
            self.stop.wait(0.05)
            snap = self.vision.snapshot()
        if snap is None:
            raise ToolError("not_available", "no camera frame yet")
        import cv2
        t, img = snap
        folder = self.run_dir / "images"
        folder.mkdir(exist_ok=True)
        self.captures += 1
        path = folder / f"{t:09d}_{self.captures:03d}.jpg"
        if not cv2.imwrite(str(path), img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY]):
            raise ToolError("internal_error", f"could not write {path}")
        st = self.op_status()
        age = self.clock.ms() - t
        res = {"path": str(path), "t_pi": t, "age_ms": age, "stale": age > CAPTURE_STALE_MS,
               "settled": t >= want, "width": int(img.shape[1]), "height": int(img.shape[0]),
               "pose": st["pose"], "tof": st["tof"], "tags": st["tags_visible"]}
        res["annotation"] = self.describe(res)
        self.event("capture", file=path.name, age_ms=age, tags=len(res["tags"]), settled=int(res["settled"]))
        return res

    @staticmethod
    def side(b):
        return "straight ahead" if abs(b) < 2 else (f"{abs(b):.0f} deg left" if b > 0 else f"{abs(b):.0f} deg right")

    def describe(self, c):
        """The text that goes with a captured frame: what the numbers say, so a model need not guess them."""
        lines = [f"Camera frame {c['width']}x{c['height']}, {c['age_ms']} ms old"
                 + (" (STALE: the camera may have stopped)" if c["stale"] else "")
                 + ("" if c["settled"] else " (taken before the car had settled)") + "."]
        p = c["pose"]
        if p:
            lines.append(f"Car pose: x={p['x']} y={p['y']} heading={p['h']} deg (home-tag frame, src={p['src']}"
                         + (", not trusted" if p["src"] == "none" else "") + ").")
        if c["tags"]:
            lines.append("Tags in view: " + "; ".join(
                f"tag {t['id']} ({t['role']}) {t['dist_mm'] / 1000:.2f} m, {self.side(t['bearing_deg'])}"
                for t in c["tags"]) + ".")
        else:
            lines.append("Tags in view: none.")
        tof = c["tof"]
        if tof:
            near = min(("left", tof["l"]), ("centre", tof["c"]), ("right", tof["r"]), key=lambda kv: kv[1])
            lines.append(f"ToF (forward only, about 30 deg either side): left {tof['l']} mm, centre {tof['c']} mm, "
                         f"right {tof['r']} mm from the sensor; nearest {near[1]} mm ({near[0]}). The sensor sits "
                         f"{wheels.tof_setback_mm():g} mm behind the front tyres.")
        else:
            lines.append("ToF: no reading.")
        lines.append("Bearings: left is positive. The lens is a wide fisheye, so straight edges near the sides bend.")
        return "\n".join(lines)

    # ---------------- vision loop and go_to_tag (demo slice of stage 09) ----------------
    def on_tags(self, t_pi, tags):
        """One processed frame from the vision loop: keep the newest sighting per tag; a tag in use (tags.yaml
        in_use) also goes to the pose filter, at most once per posefilter.FILTER_PERIOD_MS."""
        rec = self.mapping
        for tag in tags:
            with self.sight_lock:
                self.sightings[tag.id] = gototag.Sighting.from_tag(tag, t_pi)
            if rec is not None:                 # every sighting, before the pose filter can move the pose
                rec.sighting(t_pi, tag, self.map_of.get(tag.id), self.pose_at(t_pi), self.pose_src)
            m = self.map_of.get(tag.id)
            if m is None or t_pi - self.last_filtered.get(m, -posefilter.FILTER_PERIOD_MS) < posefilter.FILTER_PERIOD_MS:
                continue
            self.last_filtered[m] = t_pi
            try:
                self._tag_sighting(m, tag, t_pi)
            except (ToolError, BridgeError, ValueError) as e:
                self.event("tag_seen_failed", tag=m, detail=str(e).replace(" ", "_")[:120])

    def _still(self):
        """No motion command running, the encoders and the gyro still (the pose filter's stationary mode). A teleop
        session standing (stick released: no command in flight) counts: until 2026-11-13 it never did, so a car
        carried back in front of tag 10 with teleop on was corrected only at CAP_MM a sighting and a heading error past
        HEADING_REJECT_DEG never (run 20261113-090300-demo, 1363 s: 2.4 m and 77 deg off at the Check drive's start)."""
        tp = self.tp
        teleop = (tp is not None and tp["end"] is None and self.beh is not None and self.beh["name"] == "teleop"
                  and tp["back_cmd"] is None and tp["pano"] is None)
        beh = self.beh
        look = beh is not None and beh["name"] == "look_round" and beh.get("standing")   # a look_round's stop
        if self.exercising or (not (teleop or look) and (self.motion_lock.locked() or beh is not None)):
            return False
        st = self.br.last_st if self.br else None
        now = self.clock.ms()
        if st is None or now - st[0] > posefilter.STILL_ST_AGE_MS or st[0] < self.motion_end_t:
            return False
        m = st[1]
        return (m.get("cmd", 0) == 0 and m.get("vl", 0) == 0 and m.get("vr", 0) == 0
                and abs(m.get("gz", 0) or 0) < posefilter.STILL_GZ_DEG_S     # turned by hand: not still
                and now - self.motion_end_t >= posefilter.STILL_MS)

    def _tag_sighting(self, m, tag, t_pi):
        """One sighting of map tag m through the pose filter; a tag_seen line either way, a POSE SET when applied."""
        dist = float(tag.distance_mm)
        if dist > TAG_MAX_MM:
            self.event("tag_seen", tag=m, dist=round(dist), applied=0, why="too_far")
            return
        raw = self.map.car_pose_from_tag(m, *tag.pose)
        t = self.map.tag(m)
        if raw is None or t is None:
            self.event("tag_seen", tag=m, dist=round(dist), applied=0, why="tag_pose_unknown")
            return
        fields = {"tag": m, "dist": round(dist), "brg": round(tag.bearing_deg, 2),
                  "raw": f"{raw[0]:.0f},{raw[1]:.0f},{raw[2]:.1f}"}
        is_anchor = m in self.anchor_tag_ids
        if is_anchor and not self.pf_cfg["live_anchors"]:   # pose_filter.yaml live_anchors: false. Still recorded
            self.event("tag_seen", **fields, applied=0, why="anchors_off")   # by the mapping session (on_tags)
            return
        last = self.br.last_st if self.br else None
        if last is not None and last[0] <= self.last_set_t:     # the ST is from before the last POSE SET: a decision
            self._st(fresh=True)                                # on it would count that set's correction twice
        pose = self._pose_now()
        still = self._still()
        s = posefilter.Sighting(t_pi, m, (t["x_mm"], t["y_mm"]), dist, tag.bearing_deg, raw,
                                getattr(tag, "size_mm", None), anchor=is_anchor)
        if pose is None or (self.pose_src == "none" and not still and not self.find_hold):
            # not anchored yet and moving: until 2026-10-31 this sighting was taken whole (first_fix), heading
            # included. One sighting's angle can be 25 deg off at 3 m (run 20261031-090800), so the heading stays
            # unknown until the car stands still with a trusted window (robot/posefilter.py, Trusted heading).
            self.event("tag_seen", **fields, pose="none" if pose is None else f"{pose[0]:.0f},{pose[1]:.0f},"
                       f"{pose[2]:.0f}", mode="anchor", why="heading_unknown", applied=0)
            return
        last = self.br.last_st if self.br else None
        rate = last[1].get("gz") if last and last[1].get("hs") == "gyro" else None
        dec = self.posefilter.sighting(s, pose, still, turn_rate=rate)
        self.event("tag_seen", **fields, pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}", **dec.log_fields())
        if dec.why == "anchor_guard":
            r = dec.refused
            self.event("anchor_refused", tag=m, dx=round(r[0]), dy=round(r[1]), dh=round(r[2], 1),
                       off=round(math.hypot(dec.innov[0], dec.innov[1])) if dec.innov else None,
                       max_deg=self.pf_cfg["anchor_max_turn_deg"], max_mm=self.pf_cfg["anchor_max_jump_mm"],
                       max_off_mm=self.pf_cfg["anchor_max_disagree_mm"])
        if dec.why == "anchor_wait" and dec.untrusted != self.anchor_wait_why:
            self.event("anchor_wait", tag=m, heading=dec.untrusted, dist=round(dist), spread=round(dec.spread, 1),
                       max_mm=round(posefilter.anchor_max_mm(s.size_mm)), max_spread=posefilter.ANCHOR_SPREAD_DEG)
        self.anchor_wait_why = dec.untrusted if dec.why == "anchor_wait" else None
        if dec.applied:
            self._apply_delta(dec, f"tag{m}")

    def _apply_delta(self, dec, src):
        """Add a filter decision's delta to the pose the ESP32 holds when the POSE SET lands (posefilter.PoseSetter:
        the gyro's float heading and rate, not the integer h and the commanded wheels; 2026-11-13 diagnosis)."""
        last = self.br.last_st if self.br else None
        if last is None:
            return
        if self.clock.ms() - last[0] > posefilter.ST_FRESH_MS:    # idle polling: the car may have turned since
            self._st(fresh=True)
            last = self.br.last_st
            if self.clock.ms() - last[0] > posefilter.ST_FRESH_MS:
                self.event("pose_set_skipped", src=src, why="no_fresh_st", age_ms=self.clock.ms() - last[0])
                return
        gz = last[1].get("gz") if last[1].get("hs") == "gyro" else None
        limit = posefilter.STILL_GZ_DEG_S if dec.mode == "stationary" else posefilter.TURN_RATE_MAX_DEG_S
        if gz is not None and abs(gz) > limit:              # a set in a turn loses it (2026-11-13 diagnosis)
            self.event("pose_set_skipped", src=src, why="turning", gz=gz, mode=dec.mode)
            return
        (x, y, h), before = self.pose_setter.target(last[1], self.clock.ms() - last[0], dec.delta)
        self._pose_set(x, y, h, src, before=before, keep_carry=True, why=dec.why)

    def _sighting(self, printed):
        with self.sight_lock:
            return self.sightings.get(printed)

    def clog_line(self, behavior, what, **kw):
        if self.clog is None:
            self.clog = open(self.run_dir / "controller.log", "a", buffering=1)
        self.clog.write(f"{self.clock.ms()} {behavior} event={what}" + "".join(
            f" {k}={str(v).replace(' ', '_')}" for k, v in kw.items() if v is not None) + "\n")

    def _nav(self, **kw):
        """Mission nav_state / last_action, when a mission is active."""
        if self.mission.d["status"] != "active":
            return
        try:
            m = self.mission.update(**kw)
            self.event("mission", id=m["mission_id"], nav=m["nav_state"], version=self.mission.version)
        except ValueError:
            pass

    @staticmethod
    def _standoff(v):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or int(v) != v:
            raise ValueError("standoff_mm must be a whole number")
        if not STANDOFF_MIN_MM <= v <= STANDOFF_MAX_MM:
            raise ValueError(f"standoff_mm must be {STANDOFF_MIN_MM} to {STANDOFF_MAX_MM}")
        return int(v)

    def op_go_to_tag(self, tag_id, standoff_mm=LANDMARK_STANDOFF_MM):
        """Drive to the printed tag tag_id (the id the camera reads) and stop standoff_mm from its face."""
        if isinstance(tag_id, bool) or not isinstance(tag_id, int):
            raise ValueError("tag_id must be a whole number")
        return self._go_to_tag(tag_id, self._standoff(standoff_mm), "go_to_tag", f"tag {tag_id}")

    def op_go_to_landmark(self, landmark_id, standoff_mm=LANDMARK_STANDOFF_MM, viewpoint_mm=None):
        """A semantic house-graph target, or a legacy tag landmark with its original docking behavior."""
        standoff_mm = self._standoff(standoff_mm)
        self._look_round_first("go_to_landmark")
        lm = self.map.landmark(landmark_id) if isinstance(landmark_id, str) else None
        if lm is None or "tag" not in lm:
            return self._go_semantic(landmark_id, viewpoint_mm)
        printed = self.printed.get(lm["tag"])
        return self._go_to_tag(printed, standoff_mm, "go_to_landmark", lm["label"])

    def _go_semantic(self, name, viewpoint_mm, home=False, owner=None, find=False):
        """A house-graph target in stages (navigation.plan): straight reactive drives inside a zone, the recorded
        trail near zone changes and through trail_zones. home: the way back toward the home tag for go_home (behaviour
        go_home_trail), ending viewpoint_mm (lens) out on tag 10's normal and facing it. owner: a running behaviour
        (find_ball) that already holds the motion lock, the behaviour slot and the pose hold; it keeps them after this
        returns. Every position check is on the rear axle."""
        cfg = navigation.load()
        graph = housegraph.Store(self.state_dir).load()
        if graph is None:
            if isinstance(name, str) and self.map.landmark(name) is None:
                raise ToolError('unknown_landmark', f'no landmark {name!r}')
            raise ToolError("not_available", "no house graph has been published")
        self._can_move(None)
        status = self.op_status()
        if status['pose'] is None or status['pose']['src'] == 'none':
            raise ToolError('not_safe_to_move', 'semantic navigation needs home or a tag 10 pose fix')
        start = self._xyh(status['pose'])
        try:
            if home:
                landmark, picked_by = navigation.home_target(graph), 'home'
            else:
                landmark, picked_by = navigation.choose(graph, name, start, cfg, find=find)
            face = None if home or find or owner is not None else self._face_for(landmark, cfg)
            plan = navigation.plan(graph, landmark, start, viewpoint_mm, cfg, home=home, face=face)
        except ValueError as e:
            raise ToolError('unknown_landmark' if 'landmark' in str(e) and 'unknown' in str(e)
                            else 'bad_args', str(e)) from None
        bname = 'go_home_trail' if home else 'go_to_landmark'
        if owner is not None and owner.get('on_plan'):
            owner['on_plan'](graph, landmark, plan)
        if owner is None:
            if not self.motion_lock.acquire(blocking=False):
                raise ToolError('busy', 'another move is running')
            beh = {'name': bname, 'seqs': set(), 'abort': None, 'cancel': None}
            with self.beh_lock:
                self.beh = beh
            self.posefilter.hold()
        else:
            beh = owner
        t0, legs, why, stage_log = self.clock.ms(), [], None, []
        face_res = None
        tier0_0 = self.tier0_count
        self.event('behavior_start', name=bname, landmark=landmark['id'], picked_by=picked_by)
        self.clog_line(bname, 'plan', landmark=landmark['id'], route_mm=round(plan['length_mm']),
                       trail_route_mm=plan['trail_route_mm'] and round(plan['trail_route_mm']),
                       start_zone='+'.join(plan['start_zone']), target_zone='+'.join(plan['target_zone']),
                       stages=';'.join(self._stage_text(st) for st in plan['stages']))
        beh['deadline_ms'] = t0 + cfg['timeout_s']*1000
        try:
            self._gh_say({'said': set(), 'last_say': 0, 'cfg': gohome.load()}, 'picked',
                         "Heading home." if home else
                         f"Going to {landmark['label']} in the {landmark.get('zone_name') or 'mapped area'}.", True)
            try:
                stages = plan['stages']
                for k, stage in enumerate(stages):
                    n0 = len(legs)
                    if stage['kind'] == 'direct':
                        why = self._direct_stage(beh, stage, landmark, graph, cfg, legs)
                    else:
                        why = self._trail_stage(beh, stage, stages[k+1] if k+1 < len(stages) else None, graph, cfg,
                                                legs)
                    stage_log.append({'kind': stage['kind'], 'final': stage['final'], 'method': stage.get('method'),
                                      'zone': stage['zone'], 'why': why or 'arrived', 'legs': len(legs)-n0})
                    if why:
                        break
                if why is None:
                    if face is not None:
                        why, face_res = self._face_final(beh, face, landmark, cfg)
                    else:
                        why = self._semantic_face(beh, landmark, cfg)
            except ToolError as e:
                why = e.code
                legs.append({'arrived': False, 'why': e.code, 'detail': e.detail})
            except pathfollow.PathError as e:
                why = 'route_geometry'
                legs.append({'arrived': False, 'why': why, 'detail': str(e)})
            except BridgeError:
                why = 'link_error'
            driven = sum(l.get('distance_driven_mm', 0) or 0 for l in legs)
            end = self._pose_now()
            bearing = None if end is None else worldmap.wrap_deg(
                math.degrees(math.atan2(landmark['y_mm']-end[1], landmark['x_mm']-end[0]))-end[2])
            if face is not None and end is not None:
                # at a face: how far off square to it (the face frame's heading from the tag when it was seen)
                k = face_res.get('k_deg') if face_res else None
                bearing = worldmap.wrap_deg(180 - (end[2] - (face['normal_deg'] if k is None else k)))
            if end is None:
                why = 'link_error'
            if why is None:
                why = 'arrived' if abs(bearing) <= cfg['bearing_tolerance_deg'] else 'bearing_error'
            # the lens's range to the landmark where the car stopped (viewpoint_mm is a lens range)
            lens = None if end is None else round(math.dist(
                (end[0] + CAMERA_AHEAD_MM*math.cos(math.radians(end[2])),
                 end[1] + CAMERA_AHEAD_MM*math.sin(math.radians(end[2]))), (landmark['x_mm'], landmark['y_mm'])))
            result = {'arrived': why == 'arrived', 'why': why, 'landmark': navigation.public(landmark),
                      'picked_by': picked_by, 'viewpoint': plan['viewpoint'], 'legs': legs, 'stages': stage_log,
                      'graph_version': graph['version'], 'graph_session': graph.get('session'),
                      'route_mm': round(plan['length_mm']),
                      'trail_route_mm': plan['trail_route_mm'] and round(plan['trail_route_mm']),
                      'join_mm': round(plan['join_mm']), 'side_joins': plan['side_joins'],
                      'pivots': beh.get('pivots', 0), 'pivot_deg': round(beh.get('pivot_deg', 0)),
                      'face_backups': beh.get('face_backups', 0), 'skipped_points': beh.get('skipped', 0),
                      'distance_driven_mm': round(driven), 'end_pose': end, 'end_lens_distance_mm': lens,
                      'bearing_error_deg': bearing, 'elapsed_ms': self.clock.ms()-t0}
            # the floor sheet's row straight from the result: the fastest leg, and Tier 0 stops in legs and reactive
            # drives, at least every EVT TIER0 since the start (one in a pivot ends no leg; 2026-11-21 run 1 said 0)
            result['max_speed_mm_s'] = max([round(l.get('max_speed_mm_s') or 0) for l in legs] + [0])
            result['tier0'] = max(sum(1 for l in legs if l.get('why') == 'tier0')
                                  + sum(l.get('tier0', 0) for l in legs if l.get('mode')), self.tier0_count - tier0_0)
            result['planned_tyre_gap_mm'] = round(plan['viewpoint']['landmark_distance_mm']
                                                  - (wheels.front_mm() - CAMERA_AHEAD_MM))
            if face is not None:
                result['planned_tyre_gap_mm'] = round(face['gap_mm'])
                result['face'] = face_res or {'tag': face['tag'], 'gap_mm': None, 'lateral_mm': None,
                                              'tag_lost_at_mm': None}
            if beh['cancel']:
                result['stopped_by'] = beh['cancel']
            if not home and self.vision is not None and end is not None:
                # the end frame, for "landmark in the middle third: yes or no"
                self.motion_end_t = self.clock.ms()
                try:
                    result['frame'] = self.op_capture()['path']
                except ToolError as e:
                    result['frame_error'] = e.detail
            self.event('behavior_end', name=bname, result=why, landmark=landmark['id'])
            self.clog_line(bname, 'end', landmark=landmark['id'], why=why,
                           driven_mm=round(driven), bearing_error=bearing, elapsed_ms=result['elapsed_ms'],
                           pivots=result['pivots'], skipped=result['skipped_points'])
            self._route_record(bname, landmark, start, plan, result)
            return result
        finally:
            self._cmd_v = (0, 0)
            try:
                self._br().send('STOP')
            except (BridgeError, ToolError):
                pass
            finally:
                beh.pop('deadline_ms', None)
                if owner is None:
                    with self.beh_lock:
                        self.beh = None
                    self.motion_end_t = self.clock.ms()
                    self._release_hold()
                    self.motion_lock.release()

    @staticmethod
    def _stage_text(st):
        """One stage for a log line: direct:x,y>x,y or trail:n_points>x,y, with :final."""
        if st['kind'] == 'direct':
            text = f"direct:{st['from'][0]:.0f},{st['from'][1]:.0f}>{st['goal'][0]:.0f},{st['goal'][1]:.0f}"
        else:
            text = f"trail:{len(st['points'])}pts>{st['points'][-1][0]:.0f},{st['points'][-1][1]:.0f}"
        return text + (':final' if st['final'] else '')

    def _route_record(self, bname, landmark, start, plan, result):
        """One route/1 record per semantic behaviour in the run's planner.jsonl (docs/logging.md): the plan, how each
        stage ended and the result's summary. The MCP server's planner/1 records share the file."""
        def pt(p):
            return [round(p[0]), round(p[1])]
        stages = []
        for st, done in zip(plan['stages'], result['stages'] + [None] * len(plan['stages'])):
            rec = {'kind': st['kind'], 'final': st['final'], 'zone': st['zone'], 'method': st.get('method'),
                   'outcome': done}
            if st['kind'] == 'direct':
                rec.update({'from': pt(st['from']), 'goal': pt(st['goal']), 'length_mm': round(st['length_mm'])})
            else:
                rec['points'] = [pt(p) for p in navigation.simplify(st['points'], 80, None)]
            stages.append(rec)
        rec = {'schema': 'route/1', 'run_id': self.run_dir.name, 't_pi': self.clock.ms(), 't_wall': time.time(),
               'behavior': bname, 'landmark': landmark['id'], 'label': landmark['label'],
               'start_pose': [round(v, 1) for v in start], 'start_zone': plan['start_zone'],
               'target_zone': plan['target_zone'], 'route_mm': round(plan['length_mm']),
               'trail_route_mm': plan['trail_route_mm'] and round(plan['trail_route_mm']),
               'viewpoint': {k: (round(v) if isinstance(v, float) else v) for k, v in plan['viewpoint'].items()},
               'stages': stages,
               'result': {k: result.get(k) for k in ('why', 'arrived', 'pivots', 'pivot_deg', 'face_backups',
                                                     'skipped_points', 'distance_driven_mm', 'elapsed_ms', 'tier0',
                                                     'max_speed_mm_s', 'bearing_error_deg', 'end_pose')},
               'legs': [{k: l.get(k) for k in ('mode', 'why', 'arrived', 'distance_driven_mm', 'detail') if k in l}
                        for l in result['legs']]}
        try:
            with open(self.run_dir / 'planner.jsonl', 'a') as f:
                f.write(json.dumps(rec, default=str) + '\n')
        except OSError as e:
            self.event('route_record_failed', detail=str(e).replace(' ', '_')[:120])

    def _direct_stage(self, beh, stage, landmark, graph, cfg, legs):
        """A straight reactive drive to stage['goal']: face it (one pivot), then go_home's avoidance kept to
        direct_corridor_mm either side of the line from where the car is. A final stage on the viewpoint circle
        arrives anywhere within arrival_mm of the circle; home's normal point and the others at the point itself
        (arrival_mm final, pass_mm on the way). None when there, else why."""
        goal = stage['goal']
        pose = self._pose_now()
        tol = cfg['arrival_mm'] if stage['final'] else cfg['pass_mm']
        if math.dist(pose[:2], goal) <= tol:
            return None
        why = self._semantic_face(beh, {'x_mm': goal[0], 'y_mm': goal[1]}, cfg)
        if why:
            return why
        pose = self._pose_now()
        circle = None
        if stage['final'] and str(stage.get('method', '')).startswith('direct'):
            centre = navigation.xy(landmark)
            circle = (centre, math.dist(goal, centre))
        vmax = navigation.speed(graph, pose, goal, cfg, self.max_speed)
        res = self._reactive_drive(beh, goal, vmax, cfg, 'direct', [pose[:2], goal], tol, final=stage['final'],
                                   circle=circle, corridor=cfg['direct_corridor_mm'])
        legs.append(res)
        return None if res['arrived'] else res['why']

    def _trail_stage(self, beh, stage, after, graph, cfg, legs):
        """The trail points of one stage, one follow_path leg each. A point other than the stage's final one counts as
        passed within pass_mm. A leg the path check refuses (logged: refused), an obstacle stop or a Tier 0 goes to a recovery
        toward the point, which skips it once within skip_mm when the line on to the next point is clear. after: the
        next stage (its first goal is the last point's next). None when through, else why."""
        points = navigation.simplify(stage['points'], cfg['trail_simplify_mm'], cfg['leg_max_mm'])
        nxt_goal = None
        if after is not None:
            nxt_goal = after['goal'] if after['kind'] == 'direct' else after['points'][min(1, len(after['points'])-1)]
        prev = self._pose_now()[:2]
        for i, goal in enumerate(points):
            last = i == len(points) - 1
            final = last and stage['final']
            nxt = None if final else (points[i+1] if not last else nxt_goal)
            why = self._beh_why(beh)
            if why:
                return why
            pose = self._pose_now()
            tol = cfg['arrival_mm'] if final else cfg['pass_mm']
            if math.dist(pose[:2], goal) <= tol:
                prev = goal
                continue
            why = self._semantic_face(beh, {'x_mm': goal[0], 'y_mm': goal[1]}, cfg)
            if why:
                return why
            pose = self._pose_now()
            # Trail poses refer to the rear axle, follow_path waypoints to the front tyres. The final viewpoint: the
            # front waypoint that puts the rear axle on it. Any other point: the front tyres on the point itself, which
            # leaves the rear axle wheels.front_mm() short, inside pass_mm, so a leg never ends past a bend (run
            # 20261119-090000-demo: things just beyond two bends refused the legs and the recoveries orbited them).
            if final or math.dist(pathfollow.front_of(pose), goal) < pathfollow.FIRST_MIN_MM:
                front = navigation.front_waypoint(pose, goal)
            else:
                front = tuple(goal)
            vmax = navigation.speed(graph, pose, goal, cfg, self.max_speed)
            cols = None
            try:
                ctl = pathfollow.FollowPath([front], pose, self.clock.ms(), vmax=vmax)
                self._can_move(turn_clear_mm() if ctl.pivot else None, at_least=True)
                cols = self._grid_cols()
                self._path_problem(ctl, pose, cols, raise_=True)
                res = self._run_follow_path(ctl, [front], 'home', pose, owner=beh)
            except ToolError as e:
                if e.code != 'path_blocked':
                    raise
                self._log_refused(beh, goal, front, pose, cols, e.detail)
                res = {'arrived': False, 'why': 'path_blocked', 'detail': e.detail}
            legs.append(res)
            if res['why'] in ('path_blocked', 'obstacle', 'tier0'):
                res = self._reactive_drive(beh, goal, vmax, cfg, 'recovery', [prev, goal] + ([nxt] if nxt else []),
                                           tol, nxt=nxt, final=final)
                legs.append(res)
            if res['why'] == 'skipped':
                beh['skipped'] = beh.get('skipped', 0) + 1
                prev = goal
                continue
            if not res['arrived']:
                return res['why']
            prev = goal
        if stage['final'] and math.dist(self._pose_now()[:2], points[-1]) > cfg['viewpoint_pass_mm']:
            return 'viewpoint_error'
        return None

    def _log_refused(self, beh, goal, front, pose, cols, detail):
        """A trail leg the path check refused, as one controller.log line: the goal (rear axle) and front waypoint,
        the pose, the ToF line and grid columns, and the nearest ToF points to the leg (the blocking points)."""
        tof = self._tof() or {}
        pts = obstacles.points(cols, pose) if cols else []
        near = sorted(pts, key=lambda q: navigation.seg_dist(q, pose[:2], front))[:6]
        self.clog_line(beh['name'], 'refused', goal=f"{goal[0]:.0f},{goal[1]:.0f}", front=f"{front[0]:.0f},{front[1]:.0f}",
                       pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}",
                       tof=f"{tof.get('l')},{tof.get('c')},{tof.get('r')}",
                       cols=",".join(str(c) for c in cols) if cols else None,
                       blk=";".join(f"{q[0]:.0f},{q[1]:.0f}" for q in near) or None, detail=detail[:240])

    def _face_for(self, landmark, cfg):
        """navigation.face_points() for a landmark with a landmark_faces entry, with the tag's measured pose from the
        map (map.json, tag_set; never the house graph's learned one), or None. A face's tag stays an anchor: it is a
        destination only through landmark_faces (go_to_tag and go_home still refuse it). Raises before anything moves
        when the tag has no pose or the camera is off."""
        f = navigation.face_of(landmark, cfg)
        if f is None:
            return None
        t = self.map.tag(f['tag'])
        if t is None or t.get('x_mm') is None or t.get('heading_deg') is None:
            raise ToolError('not_available', f"{landmark['label']} ends at tag {f['tag']}'s face "
                            f"(navigation.yaml landmark_faces), and tag {f['tag']} has no measured pose: enter it "
                            "with tag_set first. Nothing moved")
        if self.vision is None:
            raise ToolError('not_available', f"{landmark['label']} ends at tag {f['tag']}'s face, which needs the "
                            "camera; start robotd with --camera")
        fp = navigation.face_points((t['x_mm'], t['y_mm'], t['heading_deg']), f['offset_mm'], f['gap_mm'],
                                    f['approach_mm'])
        return {**fp, 'tag': f['tag']}

    def _face_window(self, beh, printed, wait_s):
        """[(sighting, pose at its frame's time)] of a tag over wait_s with the car still, and why it ended early."""
        t0, out, seen = self.clock.ms(), [], set()
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            why = self._beh_why(beh)
            if why:
                return out, why
            s = self._sighting(printed)
            if s is not None and s.t_pi >= t0 and s.t_pi not in seen:
                seen.add(s.t_pi)
                out.append((s, self.pose_at(s.t_pi) or self._pose_now()))
            self.stop.wait(0.03)
        return out, None

    def _face_final(self, beh, face, landmark, cfg):
        """go_to_landmark's end at a tagged face (navigation.yaml landmark_faces, 2026-12-07), from V: face the face
        (back-ups first as anywhere), confirm its tag with the camera (a look face_look_deg each way, else
        face_tag_not_seen), onto F's line at face_settle_mm on the tag's fix (a pivot and a DRIVE; a still re-measure,
        one sidestep when off by more than face_lateral_mm; robot/facedock.py), square up, then the blind finish as go_to_tag's on a wall: DOCK ON + UNTIL at creep on the ToF to gap_mm, Tier 0
        active. Returns (why or None, the result's face entry)."""
        name, printed, preset = beh['name'], face['tag'], cfg['pivot_preset']
        res = {'tag': printed, 'gap_mm': None, 'lateral_mm': None, 'tag_lost_at_mm': None,
               'F': [round(c) for c in face['F']], 'V': [round(c) for c in face['V']]}
        why = self._semantic_face(beh, {'x_mm': face['F'][0], 'y_mm': face['F'][1]}, cfg)
        if why:
            return why, res
        window, why = self._face_window(beh, printed, cfg['face_tag_wait_s'])
        looked = 0
        for deg in (cfg['face_look_deg'], -2 * cfg['face_look_deg']):
            if window or why:
                break
            self.clog_line(name, 'face_look', tag=printed, deg=deg)
            _, _, why = self._gh_turn(beh, deg, preset)
            looked += deg
            if not why:
                self.stop.wait(0.3)
                window, why = self._face_window(beh, printed, cfg['face_tag_wait_s'])
        if why:
            return why, res
        if not window:
            self.clog_line(name, 'face_end', why='face_tag_not_seen', tag=printed, looked=round(looked))
            return 'face_tag_not_seen', res
        k, ksrc = facedock.frame_k([(s, p and p[2]) for s, p in window], face['normal_deg'])
        res.update(k_deg=round(k, 1), k_src=ksrc, seen_at_v=len(window))
        ctl = facedock.FaceFrame(k)
        ctl.fix_window(window)
        fp = ctl.to_face(self._pose_now())
        self.clog_line(name, 'face_seen', tag=printed, n=len(window), k=round(k, 1), k_src=ksrc,
                       k_map=face['normal_deg'], fpose=f"{fp[0]:.0f},{fp[1]:.0f},{fp[2]:.1f}",
                       lens=round(facedock.lens_range(fp)), lateral=round(fp[1] - face['offset_mm']))
        res['lateral_at_v_mm'] = round(fp[1] - face['offset_mm'])
        self._nav(nav_state='docking')
        # onto F's line at the settle range: one pivot and a straight DRIVE (robot/facedock.py: why not steered VEL)
        why = self._face_leg(beh, fp, facedock.axle_at_lens(cfg['face_settle_mm']), face, cfg, 'settle')
        for step in ('settle', 'sidestep'):
            if why:
                return why, self._face_measure(res, ctl, face, printed)
            # still: the tag once more (median), the car's place on the line
            self.stop.wait(0.3)
            window, why = self._face_window(beh, printed, cfg['face_tag_wait_s'])
            if why:
                return why, self._face_measure(res, ctl, face, printed)
            if window:
                ctl.fix_window(window)
            fp = ctl.to_face(self._pose_now())
            lateral = fp[1] - face['offset_mm']
            res.update({f'{step}_lateral_mm': round(lateral), f'seen_at_{step}': len(window)})
            self.clog_line(name, f'face_{step}', n=len(window), fpose=f"{fp[0]:.0f},{fp[1]:.0f},{fp[2]:.1f}",
                           lens=round(facedock.lens_range(fp)), lateral=round(lateral),
                           square=round(facedock.wrap(180 - fp[2]), 1))
            if step == 'sidestep' or abs(lateral) <= cfg['face_lateral_mm']:
                break
            why = self._face_leg(beh, fp, fp[0] - cfg['face_sidestep_mm'], face, cfg, 'sidestep')
        err = facedock.wrap(180 - fp[2])
        res['square_deg'] = round(err, 1)
        if abs(err) > cfg['face_square_deg']:
            _, _, why = self._gh_turn(beh, err, preset)
            if why:
                return why, self._face_measure(res, ctl, face, printed)
            self.stop.wait(0.3)
            fp = ctl.to_face(self._pose_now())
        # the blind finish: the ToF must see the face where the tag said (gototag._dock's check), then DOCK + UNTIL
        gap_est = facedock.front_gap(fp)
        tof = self._tof()
        if tof is None or tof['age_ms'] > gototag.TOF_FRESH_MS:
            self.clog_line(name, 'face_end', why='no_face', note='no_fresh_ToF')
            return 'no_face', self._face_measure(res, ctl, face, printed)
        g = tof['c'] - wheels.tof_setback_mm()
        tol = max(gototag.FACE_TOL_MM, gototag.FACE_TOL_FRAC * gap_est)
        if g > gap_est + tol or g < gap_est - tol:
            why = 'no_face' if g > gap_est else 'blocked'
            res['detail'] = (f"ToF centre reads {tof['c']} mm, the face should be about "
                             f"{round(gap_est + wheels.tof_setback_mm())} mm away")
            self.clog_line(name, 'face_end', why=why, tof_c=tof['c'], gap_est=round(gap_est))
            return why, self._face_measure(res, ctl, face, printed)
        rem = min(g, gap_est) - face['gap_mm']
        if rem >= gototag.DOCK_MIN_MM:
            dec = gototag.Decision('dock', 'dock', gap_mm=min(g, gap_est), rem_mm=rem,
                                   center_mm=int(round(face['gap_mm'] + wheels.tof_setback_mm())),
                                   max_mm=int(round(rem + gototag.FACE_EXTRA_MM)))
            self.clog_line(name, 'face_dock', gap_est=round(gap_est), tof_gap=round(g), rem=round(rem),
                           center_mm=dec.center_mm, max_mm=dec.max_mm)
            beh['face'] = True
            try:
                dwhy, dock = self._dock_final(self._br(), beh, dec, name, landmark['label'])
            finally:
                beh.pop('face', None)
            self._br().send('STOP')
            res['dock'] = dock
            if dwhy != 'arrived':
                return dwhy, self._face_measure(res, ctl, face, printed)
        return None, self._face_measure(res, ctl, face, printed)

    def _face_leg(self, beh, fp, x_axle, face, cfg, what):
        """One pivot (pivot_preset) and a straight DRIVE (near_preset, gyro heading hold, Tier 0 active) that put the
        rear axle on F's line at x_axle in the face frame. None, or why."""
        deg, mm = facedock.leg(fp, x_axle, face['offset_mm'])
        self.clog_line(beh['name'], 'face_leg', leg=what, deg=round(deg, 1), mm=round(mm),
                       to=f"{x_axle:.0f},{face['offset_mm']:.0f}")
        if mm < 1:
            return None
        if abs(deg) >= 1:
            _, _, why = self._gh_turn(beh, deg, cfg['pivot_preset'])
            if why:
                return why
            self.stop.wait(0.2)
        _, why = self._beh_move(beh, f"DRIVE {int(round(mm))} {cfg['near_preset']}", mm / gototag.CREEP_MM_S + 6)
        return 'tier0' if why == 'blocked' else why

    def _face_measure(self, res, ctl, face, printed):
        """The face entry's measurements after the stop: the ToF's gap to the face, and from the newest sighting of
        the tag where it was last seen (lens range to the face) and the car's lateral offset from F then."""
        self.stop.wait(0.5)
        tof = self._tof()
        if tof and tof['age_ms'] <= gototag.TOF_FRESH_MS and tof['c'] < 2000:
            res['gap_mm'] = tof['c'] - wheels.tof_setback_mm()
        last = ctl.last_seen
        s = self._sighting(printed)
        if s is not None and (last is None or s.t_pi > last[0]):
            p = self.pose_at(s.t_pi) or self._pose_now()
            fp = facedock.face_pose(s, p[2], ctl.k)
            last = (s.t_pi, fp, facedock.lens_range(fp))
        if last is not None:
            res['tag_lost_at_mm'] = round(last[2])
            res['lateral_mm'] = round(last[1][1] - face['offset_mm'])
            res['last_seen_ms_ago'] = self.clock.ms() - last[0]
        self.clog_line('go_to_landmark', 'face_result', tag=printed, gap=res['gap_mm'],
                       lateral=res['lateral_mm'], tag_lost_at=res['tag_lost_at_mm'])
        return res

    def _semantic_face(self, beh, landmark, cfg):
        why = self._beh_why(beh)
        if why:
            return why
        pose = self._pose_now()
        deg = worldmap.wrap_deg(math.degrees(math.atan2(landmark['y_mm']-pose[1],
                                                        landmark['x_mm']-pose[0]))-pose[2])
        if abs(deg) <= cfg['bearing_tolerance_deg']:
            return None
        preset = cfg['pivot_preset']
        self._can_move(None)
        hello = self.br.hello[1] if self.br.hello else {}
        ctl = gohome.GoHome(vmax=self.max_speed,
                            t0_latency_ms=int(hello.get('t0lat', gohome.T0_LATENCY_MS_OLD)))
        if not self._gh_look(ctl):
            return 'no_tof'
        tof = self._tof()
        if not tof or tof['age_ms'] > gototag.TOF_FRESH_MS:
            return 'no_tof'
        thr = max(ctl.pivot_t0(preset), turn_clear_mm())
        near = min(tof['l'], tof['c'], tof['r'])
        first_tof = tof
        backs = 0
        while near < thr:
            # Never pivot into Tier 0: back up first, enough in one go (docked at home the ToF reads about 125 mm).
            # One that came up short gets one more, as go_home's own pivots do (PRE_BACKS_MAX), before pivot_blocked:
            # 2026-12-05 on set C three back-ups ended 30 to 50 mm short and the retries did it by accident
            # (run 20261205-090200-demo; a loose rear coupling that night)
            if backs >= gohome.PRE_BACKS_MAX:
                return 'pivot_blocked'
            mm = int(gohome.pivot_back_mm(thr, near))
            self.clog_line(beh['name'], 'back', back=mm, back_why='pivot_clear', tof_min=near, t0_pivot=round(thr),
                           **({'again': backs} if backs else {}))
            self._cmd_v = (0, 0)
            _, why = self._beh_move(beh, f'DRIVE {-mm} creep', 6)
            if why:
                return 'tier0' if why == 'blocked' else why
            backs += 1
            beh['face_backups'] = beh.get('face_backups', 0) + 1
            if not self._gh_look(ctl):
                return 'no_tof'
            tof = self._tof()
            if not tof or tof['age_ms'] > gototag.TOF_FRESH_MS:
                return 'no_tof'
            near = min(tof['l'], tof['c'], tof['r'])
        if backs:
            pose = self._pose_now()
            deg = worldmap.wrap_deg(math.degrees(math.atan2(landmark['y_mm']-pose[1],
                                                            landmark['x_mm']-pose[0]))-pose[2])
        # leaving a dock (the pivot starts near something): toward the side whose columns read farther, when the long
        # way round is within the plan (gohome.near_pivot_deg; run 20261207-090000-demo, a dock exit pivot hit Tier 0)
        side_deg = gohome.near_pivot_deg(deg, tof, ctl.cfg, near_tof=first_tof)
        if side_deg != deg:
            sblk = ctl.sweep_block(pose, side_deg, ctl.mem.points(), preset)
            self.clog_line(beh['name'], 'pivot_far_side', deg=round(deg), alt=round(side_deg), l=tof['l'], r=tof['r'],
                           **({'taken': 1} if sblk is None else {'taken': 0, 'blk': f"{sblk[0]:.0f},{sblk[1]:.0f}"}))
            if sblk is None:
                deg = side_deg
        while True:
            blk = ctl.sweep_block(pose, deg, ctl.mem.points(), preset)
            if blk is None:
                break
            # the short way sweeps a corner into something (docked at the wall, a pivot to the right of the dock
            # blocked where the left passed, 2026-11-19 fake): the long way round, at most 270 deg, when that is clear
            alt = deg - math.copysign(360, deg)
            if abs(alt) <= 270 and ctl.sweep_block(pose, alt, ctl.mem.points(), preset) is None:
                self.clog_line(beh['name'], 'pivot_other_way', deg=round(deg), alt=round(alt),
                               blk=f"{blk[0]:.0f},{blk[1]:.0f}")
                deg = alt
                break
            if backs >= gohome.PRE_BACKS_MAX:
                self.clog_line(beh['name'], 'pivot_blocked', deg=round(deg), blk=f"{blk[0]:.0f},{blk[1]:.0f}")
                return 'pivot_blocked'
            # blocked both ways: back up go_home's back_mm and check again (go_home's own rule; 2026-12-07 at the
            # island's door face, 200 mm out, the face in the ToF memory blocked the way home's first pivot)
            mm = int(ctl.cfg['back_mm'])
            self.clog_line(beh['name'], 'back', back=mm, back_why='pivot_sweep', blk=f"{blk[0]:.0f},{blk[1]:.0f}",
                           **({'again': backs} if backs else {}))
            self._cmd_v = (0, 0)
            _, why = self._beh_move(beh, f'DRIVE {-mm} creep', 6)
            if why:
                return 'tier0' if why == 'blocked' else why
            backs += 1
            beh['face_backups'] = beh.get('face_backups', 0) + 1
            if not self._gh_look(ctl):
                return 'no_tof'
            pose = self._pose_now()
            deg = worldmap.wrap_deg(math.degrees(math.atan2(landmark['y_mm']-pose[1],
                                                            landmark['x_mm']-pose[0]))-pose[2])
        beh['pivots'] = beh.get('pivots', 0) + 1
        beh['pivot_deg'] = beh.get('pivot_deg', 0) + abs(deg)
        _, _, why = self._gh_turn(beh, deg, preset)
        self.stop.wait(0.3)
        self._gh_odo()
        return why or self._beh_why(beh)

    def _reactive_drive(self, beh, goal, vmax, cfg, mode, route, tol, nxt=None, final=False, circle=None,
                        corridor=None):
        """go_home's reactive geometry toward goal, a rear-axle point: a direct drive (mode 'direct', corridor: kept
        that far either side of the line from route[0] to the goal) or a recovery toward a trail point (mode
        'recovery'). One reference, the rear axle, for every check. Ends: 'arrived' within tol of the goal (or, with
        circle=(centre, r), within arrival_mm of the viewpoint circle); 'skipped' within skip_mm of a trail point when
        the straight line on to nxt is clear in the ToF memory; 'lost_route' further than lost_route_mm to the side
        of route (a polyline; navigation.sideways_dist); final: also 'arrived' going by the goal within
        viewpoint_pass_mm (navigation.passed); 'no_progress' no 150 mm nearer for recovery_timeout_s; or go_home's own stops. The controller
        (its memory and back-up budget) carries across one behaviour; the side kept starts afresh per drive."""
        ghcfg = gohome.load()
        # The navigation runner owns arrival. All measured points remain obstacles, including near the goal.
        ghcfg.update(target_mm=0)
        ctl = beh.get('recovery_ctl')
        if ctl is None:
            hello = self.br.hello[1] if self.br.hello else {}
            ctl = gohome.GoHome(ghcfg, vmax=vmax, point_goal=True,
                                t0_latency_ms=int(hello.get('t0lat', gohome.T0_LATENCY_MS_OLD)))
            beh['recovery_ctl'] = ctl
        ctl.vopen = min(gohome.PRESET_MM_S[ghcfg['open_preset']], vmax)
        ctl.reach = ctl.brake_zone(ctl.vopen)
        ctl.goal_slow = final
        ctl.corridor = (tuple(route[0][:2]), tuple(goal), corridor) if corridor else None
        ctl.commit = ctl.commit_next = ctl.pending = None
        ctl.search_dir, ctl.searched, ctl.search_odo = 0, 0.0, None
        bname = beh['name']
        event = 'drive' if mode == 'direct' else 'recover'
        route = [tuple(p[:2]) for p in route]
        n0 = dict(ctl.n)
        if not self._gh_look(ctl):
            return {'arrived': False, 'why': 'no_tof', 'mode': mode, 'recovery': mode == 'recovery',
                    'distance_driven_mm': 0}
        odo0 = ctl.odo          # after the first look: its odometry also counts the legs driven since the last drive
        standing, why, tier0s, vpeak = True, None, 0, 0
        best, best_t = math.inf, time.monotonic()
        corridor_w = car.half_width_mm() + ghcfg['side_margin_mm']
        pose = None
        while True:
            why = self._beh_why(beh)
            if why == 'tier0' and tier0s < ghcfg['tier0_max']:
                tier0s += 1
                with self.beh_lock:
                    beh['abort'] = None
                ctl.tier0()
                standing, why = True, None
                if not self._gh_look(ctl):
                    why = 'no_tof'
            if why:
                break
            pose = self._gh_odo()
            if pose is None:
                why = 'link_error'
                break
            d = math.dist(pose[:2], goal)
            if d <= tol or (circle is not None and math.dist(pose[:2], circle[0]) <= circle[1] + cfg['arrival_mm']):
                why = 'arrived'
                break
            if final and navigation.passed(pose, goal, cfg['viewpoint_pass_mm']):
                # went by the viewpoint a little to the side (2026-11-23 island: 103 mm abeam, then a metre on and a
                # U-turn on the tile strip): there, the final pivot faces the landmark
                why = 'arrived'
                self.clog_line(bname, 'passed', point=f"{goal[0]:.0f},{goal[1]:.0f}",
                               pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}", gap=round(d))
                break
            if nxt is not None and d <= cfg['skip_mm'] and all(
                    navigation.seg_dist(q, pose[:2], nxt) >= corridor_w for q in ctl.mem.points()):
                why = 'skipped'
                self.clog_line(bname, 'skip', point=f"{goal[0]:.0f},{goal[1]:.0f}", next=f"{nxt[0]:.0f},{nxt[1]:.0f}",
                               pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}", gap=round(d))
                break
            off = navigation.sideways_dist(pose, route)
            if off > cfg['lost_route_mm']:
                why = 'lost_route'
                break
            if d < best - 150:
                best, best_t = d, time.monotonic()
            elif time.monotonic() - best_t > cfg['recovery_timeout_s']:
                why = 'no_progress'
                break
            grid, tof = self._gh_grid(), self._tof()
            if grid is None or not tof or tof['age_ms'] > gototag.TOF_FRESH_MS:
                why = 'no_tof'
                break
            dec = ctl.step(time.monotonic(), pose, grid, tof['c'], goal, standing=standing,
                           tof_min=min(tof['l'], tof['c'], tof['r']))
            if dec.kind == 'vel':
                peak = max(abs(dec.vl), abs(dec.vr))
                if peak > vmax:
                    dec.vl, dec.vr = round(dec.vl*vmax/peak), round(dec.vr*vmax/peak)
                    ctl.v = (dec.vl+dec.vr)/2
                vpeak = max(vpeak, (abs(dec.vl)+abs(dec.vr))/2)
                dec.log.update(vl=dec.vl, vr=dec.vr, vcap=vmax)
            self.clog_line(bname, event, kind=dec.kind, off=round(off), **dec.log)
            if dec.kind == 'vel':
                if dec.vl == 0 and dec.vr == 0:
                    self._br().send('STOP')
                    self._cmd_v = (0, 0)
                    standing = True
                else:
                    if self._beh_send(beh, f'VEL {dec.vl} {dec.vr} {gototag.VEL_MS}') is None:
                        continue
                    self._cmd_v = (dec.vl, dec.vr)
                    standing = False
            elif dec.kind == 'turn':
                got, capped, why = self._gh_turn(beh, dec.deg, dec.preset)
                ctl.turned(got, capped)
                if not why:
                    beh['pivots'] = beh.get('pivots', 0) + 1
                    beh['pivot_deg'] = beh.get('pivot_deg', 0) + abs(got)
                if why == 'tier0' and tier0s < ghcfg['tier0_max']:
                    tier0s += 1
                    with self.beh_lock:
                        beh['abort'] = None
                    ctl.tier0(turn_deg=dec.deg)
                    why = None
                if why:
                    break
                standing = True
                if not self._gh_look(ctl):
                    why = 'no_tof'
                    break
            elif dec.kind == 'back':
                obstacle = dec.oid if dec.oid is not None else ctl._nearest_front(pose, ctl.mem.points())
                # once per obstacle, again after back_again_mm driven (gohome.GoHome.may_back)
                budget = beh.setdefault('backed_obstacles', {})
                if obstacle in budget and ctl.odo - budget[obstacle] < ghcfg['back_again_mm']:
                    why = 'back_limit'
                    break
                budget[obstacle] = ctl.odo
                self._cmd_v = (0, 0)
                _, why = self._beh_move(beh, f'DRIVE {-dec.mm} creep', 6)
                if why:
                    break
                ctl.backed_up(dec.oid)
                standing = True
                if not self._gh_look(ctl):
                    why = 'no_tof'
                    break
            else:
                why = dec.why or 'blocked'
                break
            self.stop.wait(gototag.PERIOD_MS/1000)
        self._br().send('STOP')
        self._cmd_v = (0, 0)
        self.clog_line(bname, f'{event}_end', why=why, goal=f"{goal[0]:.0f},{goal[1]:.0f}",
                       pose=pose and f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}",
                       gap=pose and round(math.dist(pose[:2], goal)),
                       off=pose and round(navigation.sideways_dist(pose, route)), driven=round(ctl.odo-odo0))
        return {'arrived': why in ('arrived', 'skipped'), 'why': why, 'mode': mode, 'recovery': mode == 'recovery',
                'distance_driven_mm': round(ctl.odo-odo0), 'tier0': tier0s, 'max_speed_mm_s': round(vpeak),
                **{k: v - n0.get(k, 0) for k, v in ctl.n.items()}}

    def op_go_home(self):
        """Reactive go-home (robot/gohome.py, reworked 2026-11-01 evening): continuous VEL with the heading held on the
        gyro, one pivot per change of direction, the side kept round each obstacle, toward the home tag (its position
        carried on the odometry while hidden), then go_to_tag's DOCK final HOME_STANDOFF_MM from it, handed over
        while moving. Home not in view at the start: pivots in steps looking for it first. No map, no planned path,
        no heading anchor. Tuning: pi/config/go_home.yaml, read at every call."""
        if self.vision is None:
            raise ToolError("not_available", "the vision loop is off; start robotd with --camera")
        try:
            cfg = gohome.load()
        except ValueError as e:
            raise ToolError("bad_config", str(e)) from None
        self._can_move(None)
        look = self._look_round_first("go_home")
        printed = self.printed[0]
        trail = self._go_home_trail(printed)
        if trail is not None and trail["why"] not in ("arrived", "bearing_error", "viewpoint_error"):
            return {"arrived": False, "why": trail["why"], "target": "home", "tag_id": printed, "trail": trail}
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        self.posefilter.hold()              # no pose resets while it runs: the memory is in the odometry frame
        self.event("tag_hold", why="go_home")
        res = None
        try:
            res = self._run_go_home(printed, cfg)
            if trail is not None:
                res["trail"] = trail
            if look is not None:
                res["look_round"] = look
            return res
        finally:
            with self.beh_lock:
                self.beh = None
            self._cmd_v = (0, 0)
            self.motion_end_t = self.clock.ms()
            self._release_hold()
            if res is not None:
                self._dock_fix(res)
            self.motion_lock.release()

    def _dock_fix(self, res):
        """A completed dock on the home tag is a known spot in the home frame: the front tyres the dock's gap from
        tag 10's face, facing it (worldmap.home_spot() with the measured gap, y 0: the dock steers onto the tag). It
        anchors the pose when nothing has yet: a session that starts with a straight-in go_home docks before a still
        sighting can fix it (the camera loses tag 10 about 0.4 m out), and semantic navigation needs the fix. An
        anchored pose keeps its own (the held sightings' correction is already in). Sets res['pose_fix']."""
        if not res.get("arrived") or res.get("dock") is None or self.stop.is_set():
            return
        if self.pose_src != "none" and self.posefilter.heading_anchored:
            return
        gap = res.get("gap_mm")
        if isinstance(gap, bool) or not isinstance(gap, (int, float)) or not 0 <= gap <= DOCK_FIX_MAX_GAP_MM:
            gap = worldmap.HOME_STANDOFF_MM
        pose = self.map.car_pose_from_tag(0, gap + wheels.front_mm(), 0, 180)
        if pose is None:
            return
        try:
            res["pose_fix"] = self._pose_set(*pose, "home_spot", anchor=True, why="dock", gap_mm=round(gap))
        except (ToolError, BridgeError) as e:
            self.event("pose_set_failed", src="home_spot", why="dock", detail=str(e).replace(" ", "_")[:120])

    def _go_home_trail(self, printed):
        """With a published house graph, an anchored pose, home not in view and the car in another zone than home's or
        more than home_direct_max_deg off tag 10's normal (navigation.yaml home_trail): the planner's way back (direct inside a
        zone, the trail between zones) to home_viewpoint_mm out on tag 10's normal, facing it, before the
        reactive go_home (which has no map and cannot find home from another room). The go_home_trail result, or
        None when it does not apply."""
        try:
            ncfg = navigation.load()
        except ValueError as e:
            raise ToolError("bad_config", str(e)) from None
        if not ncfg["home_trail"]:
            return None
        graph = housegraph.Store(self.state_dir).load()
        status = self.op_status()
        if graph is None or status["pose"] is None or status["pose"]["src"] == "none":
            return None
        s = self._sighting(printed)
        if s is not None and self.clock.ms() - s.t_pi <= SIGHTING_FRESH_MS:
            return None                     # home in view: the reactive go_home as before
        if navigation.home_direct(graph, self._xyh(status["pose"]), ncfg):
            return None
        try:
            return self._go_semantic(None, ncfg["home_viewpoint_mm"], home=True)
        except ToolError as e:
            if e.code != "bad_args":
                raise
            self.event("go_home_trail_skipped", why=e.detail)
            return None

    # ---------------- go_home: continuous, reactive (robot/gohome.py) ----------------
    GH_SAY = {
        "dead_end": "I'm boxed in and can't find a way home, so I've stopped.",
        "no_progress": "I'm not getting any closer to home, so I've stopped.",
        "tag_lost": "I've lost sight of the home tag, so I've stopped.",
        "no_target_in_view": "I've looked all round and can't see home, so I've stopped.",
        "tier0": "Something came up too close, so I've stopped.",
        "blocked": "Something is between me and home, so I've stopped.",
        "timeout": "This is taking too long, so I've stopped.",
    }
    GH_DETAIL = {
        "dead_end": "no clear lane anywhere the car could look, and too close to things to pivot either way, "
                    "even a small step, after backing up (go_home.yaml find_backs_max)",
        "no_progress": "no progress toward the home tag for too long",
        "tag_lost": "near where the home tag should be but the camera does not see it",
        "no_target_in_view": "pivoted all the way round without seeing the home tag",
        "tier0": "Tier 0 stopped the car more often than tier0_max",
        "blocked": "near home, but the ToF sees something nearer than the wall under the home tag",
        "timeout": "go_home ran out of time",
        "no_tof": "no ToF grid from the ESP32",
    }

    def _gh_odo(self, fresh=True):
        """(x, y, h) from ST (fresh: ask for one): the odometry frame (gyro heading, encoder distance)."""
        _, st = self._st(fresh)
        return None if st is None or "x" not in st else (float(st["x"]), float(st.get("y", 0)), float(st["h"]))

    def _gh_grid(self):
        br = self._br()
        c = br.send("GRID")
        br.wait_done(c, 0.5)
        return c.grid["grid"] if c.grid else None

    def _gh_look(self, ctl):
        """Standing still: a fresh pose and two grids into the memory. False when there is no ToF."""
        pose = self._gh_odo()
        g1 = self._gh_grid()
        self.stop.wait(0.08)
        g2 = self._gh_grid()
        if pose is None or g1 is None or g2 is None:
            return False
        ctl.look(g1, g2, pose)
        return True

    def _gh_say(self, gh, key, text, force=False):
        """A short spoken event: logged always, spoken when the voice is on, at most every say_min_s."""
        now = time.monotonic()
        if not force and (key in gh["said"] or now - gh["last_say"] < gh["cfg"]["say_min_s"]):
            return
        gh["said"].add(key)
        gh["last_say"] = now
        self.clog_line("go_home", "say", key=key, text=text)
        if self.speaker is not None:
            self.event("speak", text=text)

    def _pivot_ctl(self):
        """A go_home controller on the current tuning and HELLO t0lat=, for its pivot threshold (pivot_t0)."""
        hello = self.br.hello[1] if self.br and self.br.hello else {}
        return gohome.GoHome(vmax=self.max_speed, t0_latency_ms=int(hello.get("t0lat", gohome.T0_LATENCY_MS_OLD)))

    def _gh_turn(self, beh, deg, preset):
        """One pivot (TURN, ended on the gyro). (degrees turned, capped, why or None). EVT TIMEOUT is the ESP32's
        wheel travel cap (the wheels went 1.5 x as far as the angle needs: slipping or scrubbing on something);
        the gyro angle it reports is real, so go_home carries on from there instead of stopping (run
        20261101-090100-demo: TURN -41 creep reached -40 by the gyro with de=-72 and ended the run)."""
        d = int(round(deg))
        if d == 0:
            return 0.0, False, None
        self._cmd_v = (0, 0)
        e, why = self._beh_move(beh, f"TURN {d} {preset}", abs(d) / 20 + 6, cap_ok=True)
        got = float(e["deg"]) if e and "deg" in e else 0.0
        if why == "esp32_timeout":
            self.clog_line("go_home", "turn_cap", cmd=f"TURN_{d}_{preset}", deg=e.get("deg"), de=e.get("de"),
                           note="wheel_travel_cap,_gyro_angle_kept")
            return got, True, None
        if why == "blocked":
            why = "tier0"
        return (got if e and "deg" in e else float(d) if not why else 0.0), False, why

    def _gh_find_back(self, beh, ctl, n, mm, back_why, **log):
        """One back-up while looking round for home (the ESP32 caps it at 150 mm), then a fresh look. None, or why."""
        n["find_backs"] = n.get("find_backs", 0) + 1
        self.clog_line("go_home", "back", back=int(mm), back_why=back_why, n=n["find_backs"], **log)
        e, w = self._beh_move(beh, f"DRIVE {-int(mm)} creep", 6)
        if w:
            return "tier0" if w == "blocked" else w
        return None if self._gh_look(ctl) else "no_tof"

    def _gh_find(self, beh, ctl, printed, cfg, gh, n):
        """Home not in view: pivot in find_step_deg steps (left first), waiting find_wait_s after each for a sighting.
        None when it is seen, else why."""
        start = self.clock.ms()
        turned = 0.0
        sign = None
        while True:
            end = time.monotonic() + cfg["find_wait_s"]
            while time.monotonic() < end and not self.stop.is_set():
                s = self._sighting(printed)
                if s is not None and s.t_pi >= start and self.clock.ms() - s.t_pi <= SIGHTING_FRESH_MS:
                    self.clog_line("go_home", "found", turned=round(turned), gap=round(s.gap_mm),
                                   brg=f"{s.bearing_deg:+.1f}")
                    return None
                self.stop.wait(0.05)
            why = self._beh_why(beh)
            if why:
                return why
            if turned + cfg["find_step_deg"] > cfg["find_max_deg"] + 1:
                return "no_target_in_view"
            if not self._gh_look(ctl):
                return "no_tof"
            pose = self._gh_odo(fresh=False)
            pts = ctl.mem.points()
            deg = cfg["find_step_deg"]
            preset = cfg["spin_preset"]
            tof = self._tof()
            thr = ctl.pivot_t0(preset)
            if tof and tof["age_ms"] <= gototag.TOF_FRESH_MS and min(tof["l"], tof["r"]) < thr \
                    and n.get("find_backs", 0) < cfg["find_backs_max"]:
                # never pivot into Tier 0: back up just enough first (the ESP32 caps it)
                mm = int(gohome.pivot_back_mm(thr, min(tof["l"], tof["r"])))
                if why := self._gh_find_back(beh, ctl, n, mm, "pivot_clear", tof_min=min(tof["l"], tof["r"])):
                    return why
                pose = self._gh_odo(fresh=False)
                pts = ctl.mem.points()
            # 2026-11-22 (run 20261122-090000-demo, couch viewpoint): both ways blocked used to end dead_end at once,
            # 5 mm driven and no back-up. Now: a smaller step either way, else back up (find_backs_max times, the
            # ESP32's 150 mm cap) and look again; dead_end only when neither clears it
            step = None
            if sign is None:
                live = self._tof()
                live = live if live and live["age_ms"] <= gototag.TOF_FRESH_MS else None
                # the search's direction, once: near something (a dock, judged before any back-up), toward the side
                # whose columns read farther now
                fresh = tof if tof and tof["age_ms"] <= gototag.TOF_FRESH_MS else None
                side = gohome.far_side(live, cfg, near_tof=fresh) if live and fresh else 0
                sign = -1 if side < 0 else 1
            deg *= sign
            for d in (deg, -deg, sign * cfg["find_min_step_deg"], -sign * cfg["find_min_step_deg"]):
                if d and ctl.sweep_block(pose, d, pts, preset) is None:
                    step = d
                    break
            if step is None:
                if n.get("find_backs", 0) >= cfg["find_backs_max"]:
                    self.clog_line("go_home", "find_blocked", turned=round(turned), backs=n.get("find_backs", 0))
                    return "dead_end"
                if why := self._gh_find_back(beh, ctl, n, gohome.BACK_CAP_MM, "find_blocked"):
                    return why
                start = self.clock.ms()
                continue
            deg = step
            if turned == 0:
                self._gh_say(gh, "find", "I can't see home from here, looking round.", force=True)
            got, capped, why = self._gh_turn(beh, deg, preset)
            if why:
                return why
            n["find_deg"] = round(n.get("find_deg", 0) + abs(got))
            turned += abs(got)
            start = self.clock.ms()

    def _run_go_home(self, printed, cfg):
        br = self._br()
        name = "go_home"
        t0 = self.clock.ms()
        beh = {"name": name, "seqs": set(), "abort": None, "cancel": None}
        with self.beh_lock:
            self.beh = beh
        hello = self.br.hello[1] if self.br.hello else {}
        ctl = gohome.GoHome(cfg, vmax=self.max_speed,
                            t0_latency_ms=int(hello.get("t0lat", gohome.T0_LATENCY_MS_OLD)))
        gh = {"cfg": cfg, "said": set(), "last_say": 0.0}
        self.event("behavior_start", name=name, mode="continuous", tag=printed)
        self.clog_line(name, "config", vopen=round(ctl.vopen), brake_zone=round(ctl.brake_zone(ctl.vopen)),
                       t0lat=ctl.t0_latency_ms,
                       **{k: v for k, v in cfg.items()})
        self._nav(nav_state="returning", target=None)
        n = {}
        tag, tag_t, gap, beta = None, None, None, None
        best, best_t, best_odo = None, time.monotonic(), 0.0
        why, still_t, standing, grid_c, next_grid, sent_v = None, self.clock.ms(), True, None, 0.0, 0
        tier0s, ticks = 0, 0
        try:
            s = self._sighting(printed)
            if s is None or self.clock.ms() - s.t_pi > SIGHTING_FRESH_MS:
                why = self._gh_find(beh, ctl, printed, cfg, gh, n)
                still_t = self.clock.ms()
            if why is None and not self._gh_look(ctl):
                why = "no_tof"
            nxt = time.monotonic()
            while why is None:
                why = self._beh_why(beh)
                if why == "tier0" and tier0s < cfg["tier0_max"]:
                    # Tier 0 stopped a VEL: a fresh look, then the controller pivots or backs up once
                    tier0s += 1
                    with self.beh_lock:
                        beh["abort"] = None
                    why = None
                    ctl.tier0()
                    self._cmd_v, sent_v, standing = (0, 0), 0, True
                    self.clog_line(name, "tier0_recover", n=tier0s)
                    self.stop.wait(0.3)
                    still_t = self.clock.ms()
                    if not self._gh_look(ctl):
                        why = "no_tof"
                    continue
                if why:
                    break
                if self.clock.ms() - t0 > cfg["timeout_s"] * 1000:
                    why = "timeout"
                    break
                stc = br.send("STATUS")
                if grid_c is None and time.monotonic() >= next_grid:
                    grid_c = br.send("GRID")
                    next_grid = time.monotonic() + 1.0 / max(1, cfg["grid_hz"])
                br.wait_done(stc, 0.08)
                pose = self._gh_odo(fresh=False)
                if pose is None:
                    why = "link_error"
                    break
                grid = None
                if grid_c is not None and grid_c.grid is not None:
                    grid, grid_c = grid_c.grid["grid"], None
                elif grid_c is not None and grid_c.reply is not None and grid_c.grid is None and grid_c.evt is None \
                        and time.monotonic() > next_grid:
                    grid_c = None
                s = self._sighting(printed)
                if s is not None and (tag_t is None or s.t_pi > tag_t):
                    # the pose at the frame's time; without one, only a frame taken since the car stopped
                    p = self.pose_at(s.t_pi) or (pose if s.t_pi >= still_t and standing else None)
                    if p is not None:
                        tag, tag_t = gohome.tag_xy(p, s.dist_mm, s.bearing_deg), s.t_pi
                if tag is None:
                    why = "tag_lost"
                    break
                seen = s is not None and self.clock.ms() - s.t_pi <= SIGHTING_FRESH_MS
                tof = self._tof()
                fresh = tof and tof["age_ms"] <= gototag.TOF_FRESH_MS
                tof_c = tof["c"] if fresh else None
                tof_min = min(tof["l"], tof["r"]) if fresh else None      # all 8 columns: what Tier 0 compares
                beta, gap = gohome.goal_of(pose, tag)
                if best is None or gap < best - cfg["progress_step_mm"]:
                    best, best_t, best_odo = gap, time.monotonic(), ctl.odo
                elif (time.monotonic() - best_t > cfg["no_progress_s"]
                      or ctl.odo - best_odo > cfg["no_progress_mm"]):
                    why = "no_progress"
                    break
                dec = ctl.step(time.monotonic(), pose, grid, tof_c, tag, seen, s.gap_mm if seen else None, standing,
                               tof_min=tof_min)
                ticks += 1
                if dec.say:
                    self._gh_say(gh, *dec.say)
                if dec.kind != "vel" or ticks % 5 == 0 or dec.log.get("note") or dec.log.get("released"):
                    self.clog_line(name, dec.kind, **dec.log)
                if dec.kind == "vel":
                    if dec.vl == 0 and dec.vr == 0:
                        if sent_v:
                            br.send("STOP")
                        sent_v, standing = 0, True
                        self._cmd_v = (0, 0)
                        still_t = self.clock.ms()
                        self.stop.wait(0.25)
                        if not self._gh_look(ctl):
                            why = "no_tof"
                        nxt = time.monotonic()
                        continue
                    if self._beh_send(beh, f"VEL {dec.vl} {dec.vr} {gototag.VEL_MS}") is None:
                        continue
                    m = (dec.vl + dec.vr) / 2
                    self._cmd_v, sent_v, standing = (m, m), m, False
                elif dec.kind == "turn":
                    got, capped, why = self._gh_turn(beh, dec.deg, dec.preset)
                    hit = why == "tier0"
                    if hit and tier0s < cfg["tier0_max"]:
                        with self.beh_lock:
                            beh["abort"] = None
                        tier0s += 1
                        self.clog_line(name, "tier0_recover", n=tier0s, during="turn")
                        why = None
                    if why:
                        break
                    ctl.turned(got, capped)
                    if hit:
                        ctl.tier0(turn_deg=dec.deg)         # backs up next, never the same pivot from here
                    sent_v, standing = 0, True
                    still_t = self.clock.ms()
                    if not self._gh_look(ctl):
                        why = "no_tof"
                    nxt = time.monotonic()
                    continue
                elif dec.kind == "back":
                    self._cmd_v = (0, 0)
                    e, w = self._beh_move(beh, f"DRIVE {-dec.mm} creep", 6)
                    if w:
                        why = "tier0" if w == "blocked" else w
                        break
                    ctl.backed_up(dec.oid)
                    sent_v, standing = 0, True
                    still_t = self.clock.ms()
                    if not self._gh_look(ctl):
                        why = "no_tof"
                    nxt = time.monotonic()
                    continue
                elif dec.kind == "wait":
                    if sent_v:
                        br.send("STOP")
                        sent_v = 0
                    t_end = time.monotonic() + cfg["tag_wait_s"]
                    while time.monotonic() < t_end and not self.stop.is_set():
                        s = self._sighting(printed)
                        if s is not None and self.clock.ms() - s.t_pi <= SIGHTING_FRESH_MS:
                            break
                        self.stop.wait(0.1)
                    s = self._sighting(printed)
                    if s is None or self.clock.ms() - s.t_pi > SIGHTING_FRESH_MS:
                        why = "tag_lost"
                        break
                    standing = True
                    nxt = time.monotonic()
                    continue
                elif dec.kind == "handoff":
                    why = "handoff"
                    break
                else:
                    why = dec.why
                    break
                nxt += 0.1
                self.stop.wait(max(0.0, nxt - time.monotonic()))
        except BridgeError as e:
            why = "link_error"
            self.clog_line(name, "error", detail=str(e)[:100])
        route = {**ctl.n, **n, "driven_mm": round(ctl.odo), "max_v": round(ctl.max_v), "obstacles": ctl.mem.next_id - 1}
        if why == "handoff":
            self.clog_line(name, "handoff", gap=round(gap), brg=f"{beta:+.1f}", v=round(ctl.v), **route)
            self.event("go_home_handoff", gap_mm=round(gap), pivots=ctl.n["pivots"], v=round(ctl.v))
            self._gh_say(gh, "dock", "Home in sight, docking.", force=True)
            s = self._sighting(printed)
            res = self._run_go_to_tag(printed, worldmap.HOME_STANDOFF_MM, name, "home", s, v0=ctl.v,
                                     announce=False)
            res["route"] = route
            res["elapsed_ms"] = self.clock.ms() - t0
            return res
        if br and not br.error:
            try:
                br.send("STOP")
            except BridgeError:
                why = "link_error"
        res = {"arrived": False, "why": why, "target": "home", "tag_id": printed,
               "gap_mm": None if gap is None else round(gap), "gap_src": "estimate", "route": route,
               "elapsed_ms": self.clock.ms() - t0}
        if why in self.GH_DETAIL:
            res["detail"] = self.GH_DETAIL[why]
        if why == "stopped":
            res["stopped_by"] = beh["cancel"]
        if why in self.GH_SAY:
            self._gh_say(gh, "end", self.GH_SAY[why], force=True)
        self.clog_line(name, "finish", why=why, gap=res["gap_mm"], elapsed_ms=res["elapsed_ms"], **route)
        self.event("behavior_end", name=name, result=why, gap_mm=res["gap_mm"])
        self._nav(nav_state="idle", last_action={"tool": name, "args": {}, "result": why})
        return res

    def _target_info(self, printed):
        """tags.yaml's entry for a tag robotd may drive to. An anchor (pose correction only, 2026-11-08) is refused
        before anything moves: go_to_tag, go_to_landmark, go_home and docking only ever target home or the doorway."""
        info = self.tag_info.get(printed, {})
        if not is_target(info):
            raise ValueError(f"tag {printed} is an anchor tag: it only corrects the pose and is never a target "
                             f"(home is tag {self.printed[0]})")
        return info

    def _go_to_tag(self, printed, standoff, name, target):
        self._target_info(printed)
        if self.vision is None:
            raise ToolError("not_available", "the vision loop is off; start robotd with --camera")
        self._can_move(None)            # the target itself may be the nearest thing: Tier 0 and DOCK guard the end
        s = self._sighting(printed)
        age = None if s is None else self.clock.ms() - s.t_pi
        if age is None or age > SIGHTING_FRESH_MS:
            raise ToolError("no_target_in_view", f"tag {printed} ({target}) is not in view (last seen "
                            f"{'never' if age is None else f'{age / 1000:.1f} s ago'}); the car did not move. "
                            "Turn toward it first")
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        try:
            return self._run_go_to_tag(printed, standoff, name, target, s)
        finally:
            with self.beh_lock:
                self.beh = None
            self.motion_end_t = self.clock.ms()
            self.motion_lock.release()

    def _beh_why(self, beh):
        if self.stop.is_set():
            return "shutdown"
        if self.latched:
            return "latched"
        if beh["abort"]:
            return beh["abort"]
        if beh["cancel"]:
            return "stopped"
        if beh.get('deadline_ms') is not None and self.clock.ms() >= beh['deadline_ms']:
            return 'timeout'
        return None

    def _run_go_to_tag(self, printed, standoff, name, target, s0, v0=0.0, announce=True):
        br = self._br()
        t0 = self.clock.ms()
        info = self._target_info(printed)
        face = info.get("mount") in FACE_MOUNTS
        ctl = gototag.GoToTag(printed, standoff, t0, vmax=self.max_speed, face=face, v0=v0)
        beh = {"name": name, "seqs": set(), "abort": None, "cancel": None, "face": face}
        with self.beh_lock:
            self.beh = beh
        if announce:            # go_home's hand-over: its own behavior_start was the one ("Heading home." once)
            self.event("behavior_start", name=name, tag=printed, standoff=standoff, target=target)
        lost_at = None
        if info.get("height_mm") is not None:   # where the camera should lose a raised tag (gototag.tag_lost_dist_mm)
            lost_at = round(gototag.tag_lost_dist_mm(float(info["height_mm"]), float(info["size_mm"]))
                            - wheels.camera_to_front_mm())
        self.clog_line(name, "start", tag=printed, standoff=standoff, target=target, dock_final=int(ctl.dock_final),
                       vmax=round(ctl.vmax), mount=info.get("mount", "flat"), height=info.get("height_mm"),
                       lost_at_gap=lost_at,
                       gap=round(s0.gap_mm), brg=f"{s0.bearing_deg:+.1f}")
        self._nav(nav_state="returning" if name == "go_home" else "navigating", target=None)
        why, dock, moved, dec_note = None, None, False, None
        nxt = time.monotonic()
        try:
            while True:
                why = self._beh_why(beh)
                if why:
                    break
                dec = ctl.step(self.clock.ms(), self._sighting(printed), self._tof())
                if dec.action == "vel":
                    with self.beh_lock:
                        if beh["abort"] or beh["cancel"]:
                            continue
                        c = br.send(f"VEL {dec.vl} {dec.vr} {gototag.VEL_MS}")
                        beh["seqs"].add(c.seq)
                        beh["last_vel_ms"] = self.clock.ms()
                    moved = True
                    self.clog_line(name, "tick", seq=c.seq, **dec.log_fields())
                elif dec.action == "dock":
                    self.clog_line(name, "tick", **dec.log_fields())
                    why, dock = self._dock_final(br, beh, dec, name, target)
                    moved = True
                    break
                else:
                    self.clog_line(name, "tick", **dec.log_fields())
                    why, dec_note = dec.why, dec.note
                    break
                nxt += gototag.PERIOD_MS / 1000
                self.stop.wait(max(0.0, nxt - time.monotonic()))
        except BridgeError as e:
            why = "link_error"
            self.clog_line(name, "error", detail=str(e)[:100])
        t_stop = self.clock.ms()
        if moved and br and not br.error:
            try:
                br.send("STOP")
            except BridgeError:
                why = "link_error"
        gap = self._final_gap(printed, t_stop, ctl, dock, wait=moved and why != "shutdown")
        res = {"arrived": why == "arrived", "why": why, "tag_id": printed, "target": target, "standoff_mm": standoff,
               **gap, "elapsed_ms": self.clock.ms() - t0, "max_speed_mm_s": round(ctl.max_v),
               "dock_final": ctl.dock_final, "face": face}
        if why in ("no_face", "blocked") and dec_note:
            res["detail"] = dec_note
        if why == "stopped":
            res["stopped_by"] = beh["cancel"]
        if dock is not None:
            res["dock"] = dock
            if why == "no_face" and dock.get("detail"):
                res["detail"] = dock["detail"]
        self.clog_line(name, "end", why=why, gap=gap["gap_mm"], gap_src=gap["gap_src"],
                       elapsed_ms=res["elapsed_ms"], max_v=res["max_speed_mm_s"])
        if dock is not None:
            if why == "arrived":
                self.event("dock_done", name=name, target=target, gap_mm=gap["gap_mm"])
            else:
                self.event("dock_failed", name=name, target=target, why=why)
        self.event("behavior_end", name=name, result="done" if why == "arrived" else why, gap_mm=gap["gap_mm"])
        self._nav(nav_state="idle", last_action={"tool": name, "args": {"tag": printed, "standoff_mm": standoff},
                                                 "result": why})
        return res

    def _dock_final(self, br, beh, dec, name, target):
        """DOCK ON + UNTIL at creep: Tier 0 at 80 mm on the ToF for this one command; ends on the ToF (a box face) or at the
        encoder distance left. Returns (why, {kind, why, dist, center, start_gap})."""
        self.event("dock_start", name=name, target=target)
        self._nav(nav_state="docking")
        body = f"UNTIL {dec.center_mm} creep {dec.max_mm}"
        with self.beh_lock:
            if why := self._beh_why(beh):
                return why, None
            d, c = br.send("DOCK ON", body)
            beh["seqs"].add(c.seq)
        self.clog_line(name, "cmd", cmd=f"DOCK_ON+{body.replace(' ', '_')}", seq=c.seq)
        info = {"start_gap": round(dec.gap_mm), "center_mm": dec.center_mm, "max_mm": dec.max_mm}
        ok = br.wait_reply(c, 0.5)
        if beh.get("last_vel_ms") is not None:
            # last VEL sent to the UNTIL's ACK: the handoff must not pause (each VEL runs VEL_MS, so under that the
            # wheels never stop between them)
            info["vel_to_ack_ms"] = self.clock.ms() - beh["last_vel_ms"]
            self.clog_line(name, "handoff", seq=c.seq, vel_to_ack_ms=info["vel_to_ack_ms"], acked=int(c.acked),
                           vel_ms=gototag.VEL_MS)
        if not ok:
            return "link_error", info
        if not c.acked or not d.acked:
            info["rej"] = (c.reply or d.reply or {}).get("reason")
            return "rejected", info
        end = time.monotonic() + dec.max_mm / gototag.CREEP_MM_S * 2 + 3
        why = None
        while not c.evt:
            why = self._beh_why(beh)
            if why and why not in ABORT_KINDS.values():
                break                           # a stop op or shutdown: the runner sends STOP
            if time.monotonic() > end:
                why = "link_error"
                break
            br.wait_evt(c, 0.1)
        if c.evt:
            e = c.evt
            info.update(kind=e["kind"], dist=e.get("dist"), until_why=e.get("why"), center=e.get("center"))
            self.clog_line(name, "evt", seq=c.seq, kind=e["kind"], dist=e.get("dist"), why=e.get("why"))
            if e["kind"] == "DONE":
                why = "arrived"
                if beh.get("face") and e.get("why") == "max":
                    # a box face: ended on the encoders, not the ToF. Arrived only if the ToF now sees the face at
                    # about the stand-off.
                    self.stop.wait(0.15)
                    tof = self._tof()
                    g = (None if tof is None or tof["age_ms"] > gototag.TOF_FRESH_MS
                         else tof["c"] - wheels.tof_setback_mm())
                    info["face_gap_mm"] = g
                    if g is None or g > dec.center_mm - wheels.tof_setback_mm() + FACE_ARRIVE_TOL_MM:
                        why = "no_face"
                        info["detail"] = (f"ended on the encoders and the ToF does not see the box face at the "
                                          f"stand-off (reads {'nothing fresh' if g is None else f'{g} mm from the front'})")
            elif e["kind"] in ABORT_KINDS:
                why = ABORT_KINDS[e["kind"]]
            else:
                why = why or self._beh_why(beh) or "cancelled"
        return why, info

    def _final_gap(self, printed, t_stop, ctl, dock, wait=True):
        """The front-to-tag gap after the stop: ToF (when it agrees with another estimate, or the UNTIL ended on
        it), else the camera (a frame taken after the stop), else dead reckoning."""
        if wait:
            self.stop.wait(0.5)                 # settle, and let a frame taken after the stop arrive
        est = {}
        s = self._sighting(printed)
        if s is not None and s.t_pi >= t_stop + 100:
            est["camera"] = round(s.gap_mm)
        tof = self._tof()
        if tof and tof["age_ms"] <= gototag.TOF_FRESH_MS and tof["c"] < 2000:
            est["tof"] = tof["c"] - wheels.tof_setback_mm()
        if dock and dock.get("dist") is not None:
            est["odometry"] = dock["start_gap"] - dock["dist"]
        elif ctl.gap is not None:
            est["odometry"] = round(ctl.gap)
        src = None
        if "tof" in est:
            others = [v for k, v in est.items() if k != "tof"]
            if (dock and dock.get("until_why") == "tof") or any(abs(est["tof"] - v) <= max(
                    gototag.TOF_AGREE_MM, gototag.TOF_AGREE_FRAC * v) for v in others):
                src = "tof"
        if src is None:
            src = "camera" if "camera" in est else ("odometry" if "odometry" in est else None)
        return {"gap_mm": est.get(src), "gap_src": src, "gap_estimates": est}

    # ---------------- objects: scan_360 and approach_object (stage 09 Spin scan and Approach, Demo 3) ----------------
    def _tof_for_fuse(self):
        tof = self.br.last_tof if self.br else None
        return None if tof is None else {"c": tof[1]["c"], "t_pi": tof[0]}

    def pose_at(self, t):
        """(x, y, h) at Pi time t from the ST lines around it (h unwrapped between them), or None when no ST line is
        within POSE_AT_MAX_MS. h comes from the gyro while ST hs=gyro (fw 2.2.0 on)."""
        with self.obj_lock:
            hist = list(self.st_hist)
        if not hist:
            return None
        after = next((i for i, e in enumerate(hist) if e[0] >= t), None)
        if after is None or after == 0:
            e = hist[-1] if after is None else hist[0]
            return e[1:4] if abs(e[0] - t) <= POSE_AT_MAX_MS else None
        a, b = hist[after - 1], hist[after]
        if min(t - a[0], b[0] - t) > POSE_AT_MAX_MS:
            return None
        f = (t - a[0]) / max(1, b[0] - a[0])
        dh = (b[3] - a[3] + 180) % 360 - 180
        return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), objects.wrap(a[3] + f * dh))

    def on_objects(self, t_pi, objs, frame):
        """One frame's objects from the vision loop: kept for the behaviours and the world state; during a scan,
        tagged with the pose at the frame's time."""
        with self.obj_lock:
            self.obj_frames.append((t_pi, objs))
        watch = self.ball_watch
        if watch is not None and objs:
            watch.frame(t_pi, objs, self.pose_at(t_pi))
        scan = self.scan_live
        if scan is None:
            return
        pose = self.pose_at(t_pi)
        if pose is None:
            scan.skipped += 1
            return
        if objs and frame is None and self.vision is not None:      # the simulated camera: render the room
            snap = self.vision.snapshot()
            frame = snap[1] if snap else None
        scan.add(t_pi, pose, objs, frame, annotate=self._annotate)

    def _annotate(self, frame, objs):
        from robot.vision import Result, Vision
        if self._viz is None:
            self._viz = Vision()
        return self._viz.annotate(frame, Result(0, objects=list(objs)))

    def _visible_objects(self):
        now = self.clock.ms()
        with self.obj_lock:
            fr = self.obj_frames[-1] if self.obj_frames else None
        if fr is None or now - fr[0] > OBJ_VISIBLE_MS:
            return []
        return [{"label": o.cls, "conf": round(o.conf, 2), "bearing_deg": round(o.bearing_deg, 1),
                 "dist_mm": None if o.dist_mm is None else round(o.dist_mm), "dist_src": o.dist_src,
                 "age_ms": now - fr[0]} for o in sorted(fr[1], key=lambda o: -o.conf)]

    def _need_objects(self):
        if self.vision is None or self.vision.objects is None:
            raise ToolError("not_available", "object detection is off; start robotd with --camera --yolo "
                            "(demo_up.sh --yolo)")

    def _beh_send(self, beh, *bodies, cap_ok=False):
        """Send motion lines as part of the behaviour (their EVTs can abort it). None if it was already ended.
        cap_ok: their EVT TIMEOUT (a gyro TURN's wheel travel cap) is the caller's to handle, not an abort; registered
        under beh_lock with the send, so the reader cannot see the EVT first."""
        with self.beh_lock:
            if self._beh_why(beh):
                return None
            cs = self.br.send(*bodies)
            for c in (cs if isinstance(cs, tuple) else (cs,)):
                beh["seqs"].add(c.seq)
                if cap_ok:
                    beh.setdefault("cap_ok", set()).add(c.seq)
            beh["last_vel_ms"] = self.clock.ms()
        return cs

    def _beh_move(self, beh, body, timeout_s, cap_ok=False):
        """One whole ESP32 command (TURN) inside a behaviour: (EVT dict or None, why or None). cap_ok: _beh_send."""
        c = self._beh_send(beh, body, cap_ok=cap_ok)
        if c is None:
            return None, self._beh_why(beh)
        if not self.br.wait_reply(c, 0.5):
            return None, "link_error"
        if not c.acked:
            return {"rej": c.reply["reason"]}, "rejected"
        pivots = beh.get("find_pivots") if body.startswith("TURN ") else None
        if pivots is not None:
            pivots.append({"command_deg": int(body.split()[1]), "turned_deg": None})
        end = time.monotonic() + timeout_s
        while not c.evt:
            why = self._beh_why(beh)
            if why and why not in ABORT_KINDS.values():
                if "find_pivots" not in beh:
                    return None, why
                if why == "stopped":
                    self.br.wait_evt(c, 0.15)
                if pivots is not None and c.evt:
                    pivots[-1]["turned_deg"] = c.evt.get("deg")
                return c.evt, why
            if time.monotonic() > end:
                return None, "link_error"
            self.br.wait_evt(c, 0.1)
        e = c.evt
        if pivots is not None:
            pivots[-1]["turned_deg"] = e.get("deg")
        self.clog_line(beh["name"], "evt", cmd=body.replace(" ", "_"), seq=c.seq, kind=e["kind"], deg=e.get("deg"),
                       hs=e.get("hs"))
        if e["kind"] == "DONE":
            return e, None
        return e, {"TIER0": "blocked", "STALL": "stall", "TIMEOUT": "esp32_timeout"}.get(e["kind"], "stopped")

    def _find_hold_on(self, why):
        self.find_hold_until = None
        if not self.find_hold:
            self.find_hold = True
            if not self.posefilter.holding:
                self.posefilter.hold()
            self.event("tag_hold", why=why)

    def _find_release(self, why):
        if not self.find_hold:
            return
        self.find_hold, self.find_hold_until = False, None
        self.event("tag_hold_release", why=why)
        self._release_hold()

    def op_scan_360(self, direction="left"):
        """A slow pivot of 360 degrees by the gyro (VEL at creep, no TURN), YOLO on every frame: the objects found,
        with home-frame bearings, distances and a contact sheet. Blocks until the car stops (about 10 s)."""
        if direction not in ("left", "right"):
            raise ValueError('direction must be "left" or "right"')
        self._need_objects()
        self._can_move(turn_clear_mm(), at_least=True)
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        self._find_hold_on("scan_360")
        try:
            return self._run_scan(direction)
        finally:
            self.find_hold_until = time.monotonic() + FIND_HOLD_S      # kept for the approach_object after it
            self.scan_live = None
            self._saving("scan_360", False)
            with self.beh_lock:
                self.beh = None
            self.motion_end_t = self.clock.ms()
            self.motion_lock.release()

    def _run_scan(self, direction):
        br = self._br()
        t0 = self.clock.ms()
        name = "scan_360"
        beh = {"name": name, "seqs": set(), "abort": None, "cancel": None}
        with self.beh_lock:
            self.beh = beh
        self.event("behavior_start", name=name, direction=direction)
        _, st0 = self._st()
        gyro = bool(st0 and st0.get("hs") == "gyro")
        key = "hg" if gyro and "hg" in st0 else "h"
        d = 1 if direction == "left" else -1
        self.clog_line(name, "start", direction=direction, heading_src="gyro" if gyro else "encoders",
                       h=st0 and st0.get("h"))
        scan = objects.Scan()
        scan.skipped = 0
        self._saving("scan_360", self.save_frames)
        self.scan_live = scan
        last, last_ms, turned = st0.get(key, 0.0), st0.get("ms"), 0.0
        mark_t, mark_turned = time.monotonic(), 0.0
        why = None
        nxt = time.monotonic()
        t_end = nxt + SCAN_TIMEOUT_S
        try:
            while True:
                why = self._beh_why(beh)
                if why:
                    break
                c = self._beh_send(beh, f"VEL {-d * SCAN_MM_S} {d * SCAN_MM_S} {gototag.VEL_MS}")
                if c is None:
                    why = self._beh_why(beh)
                    break
                br.send("STATUS")
                s = br.last_st[1] if br.last_st else None
                if s is not None and s.get("ms") != last_ms and key in s:
                    turned += objects.wrap(s[key] - last)
                    last, last_ms = s[key], s.get("ms")
                if d * turned >= SCAN_DEG - SCAN_STOP_EARLY_DEG:
                    why = "done"
                    break
                if time.monotonic() > t_end:
                    why = "timeout"
                    break
                if time.monotonic() - mark_t > SCAN_STUCK_S:
                    if abs(turned - mark_turned) < SCAN_STUCK_DEG:
                        why = "stuck"
                        break
                    mark_t, mark_turned = time.monotonic(), turned
                nxt += gototag.PERIOD_MS / 1000
                self.stop.wait(max(0.0, nxt - time.monotonic()))
        except BridgeError:
            why = "link_error"
        if br and not br.error:
            try:
                br.send("STOP")
            except BridgeError:
                why = "link_error"
        if why != "shutdown":
            self.stop.wait(0.5)                 # the coast, and the last frames while still
        _, st = self._st()
        if st is not None and key in st and st.get("ms") != last_ms:
            turned += objects.wrap(st[key] - last)
        self.scan_live = None
        found = scan.objects(pose_now=(st["x"], st.get("y", 0), st["h"]) if st and "x" in st else None)
        sheet_path = None
        sheet = scan.contact_sheet(found)
        if sheet is not None:
            import cv2
            self.scans += 1
            folder = self.run_dir / "scans"
            folder.mkdir(exist_ok=True)
            sheet_path = folder / f"scan_{self.scans}_{t0}.jpg"
            cv2.imwrite(str(sheet_path), sheet, [cv2.IMWRITE_JPEG_QUALITY, 80])
        frame = "home" if self.pose_src != "none" else "start"
        self.last_scan = {"t": self.clock.ms(), "objects": found, "frame": frame, "complete": why == "done"}
        res = {"complete": why == "done", "why": why, "turned_deg": round(turned), "direction": direction,
               "heading_src": "gyro" if gyro else "encoders", "frame": frame, "frames": scan.n_frames,
               "frames_without_pose": scan.skipped,
               "objects": [{k: v for k, v in o.items() if not k.startswith("t_")} for o in found],
               "contact_sheet": str(sheet_path) if sheet_path else None, "elapsed_ms": self.clock.ms() - t0}
        for o in found:
            self.clog_line(name, "object", label=o["label"], conf=o["conf"], frames=o["frames"],
                           brg=o["bearing_deg"], rel=o.get("rel_bearing_deg"), dist=o["dist_mm"], src=o["dist_src"])
        self.clog_line(name, "end", why=why, turned=round(turned), frames=scan.n_frames, found=len(found))
        self.event("behavior_end", name=name, result="done" if why == "done" else why, found=len(found))
        return res

    def _newest(self, cls, since=None, near_bearing=None):
        """(t_pi, Obj) of class cls in the newest frame that has one (after since), or (None, None)."""
        with self.obj_lock:
            frames = list(self.obj_frames)
        for t, objs in reversed(frames):
            if since is not None and t <= since:
                break
            o = objects.pick(objs, cls, near_bearing)
            if o is not None:
                return t, o
        return None, None

    def _wait_object(self, cls, timeout_s, since, max_bearing=None, owner=None):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end and not self.stop.is_set():
            if owner is not None and self._beh_why(owner):
                break
            t, o = self._newest(cls, since, 0.0)
            if o is not None and (max_bearing is None or abs(o.bearing_deg) <= max_bearing):
                return t, o
            self.stop.wait(0.05)
        return None, None

    def _measure(self, cls, seconds, owner=None, near_bearing=0.0, track=None):
        """The car still: median gap (front tyres to the object's near side) and bearing over seconds of frames, waiting
        up to APPROACH_MEASURE_MAX_S for APPROACH_MEASURE_MIN frames with it (YOLO kept the yellow ball at 40 cm in 2
        frames of 6 a second: run 20261122-090000-demo, piano try 1). The object in each frame is the one nearest
        near_bearing (two balls in view: the one being followed). A frame without a range counts for the bearing. No
        range in any frame (or no frame at all): the track's (the ball's odometry position from an earlier sighting
        with a range), gap_src track. None when there is neither."""
        t0 = self.clock.ms()
        self.stop.wait(seconds)
        end = time.monotonic() + max(0.0, APPROACH_MEASURE_MAX_S - seconds)
        while True:
            with self.obj_lock:
                frames = [f for f in self.obj_frames if f[0] > t0]
            hits = [(t, objects.pick(objs, cls, near_bearing)) for t, objs in frames]
            hits = [(t, o) for t, o in hits if o is not None]
            if len(hits) >= APPROACH_MEASURE_MIN or time.monotonic() >= end or self.stop.is_set():
                break
            self.stop.wait(0.1)
        pose = self._gh_odo()           # still: one pose for every frame
        gaps, brgs = [], []
        for t, o in hits:
            if owner is not None:
                self._find_track(owner, t, o, pose=pose)
            brgs.append(o.bearing_deg)
            d = findball.range_mm(o) if cls == findball.LABEL else objects.floor_mm(o)
            if d is not None:
                gaps.append(d - objects.radius_mm(cls) - wheels.camera_to_front_mm())
                if track is not None:
                    track.see(pose, o, t)
        import statistics
        out = {"gap": statistics.median(gaps) if gaps else None, "bearing": statistics.median(brgs) if brgs else None,
               "n": len(hits), "n_gap": len(gaps), "frames": len(frames), "gap_src": "camera" if gaps else None}
        if not hits:                    # not seen at all: lost (the track alone would dock on a ball that rolled away)
            return None
        if out["gap"] is None:          # seen, but no range in any frame
            pred = track.predict(pose, objects.radius_mm(cls), wheels.camera_to_front_mm()) if track else None
            if pred is None:
                return None
            out["gap"], out["gap_src"] = pred[0], "track"
        return out

    def op_find_ball(self, landmark):
        """Navigate to a semantic landmark, search for a sports ball and dock."""
        if not isinstance(landmark, str) or not landmark.strip():
            raise ValueError("landmark must be a house-graph id or name")
        cfg = findball.load()
        self._need_objects()
        self._look_round_first("find_ball")
        beh = {"name": "find_ball", "seqs": set(), "abort": None, "cancel": None}
        with self.beh_lock:
            if not self.motion_lock.acquire(blocking=False):
                raise ToolError("busy", "another move is running")
            self.beh = beh
        t0, tier0_0 = self.clock.ms(), self.tier0_count
        res = {"found": False, "looks": [], "pivots": [], "creep_mm": 0, "dock_gap_mm": None,
               "celebration": None, "sighting_written": False}
        try:
            self._find_hold_on("find_ball")
            res["why"] = self._run_find_ball(beh, landmark, cfg, res)
        except ToolError as e:
            if e.code == "unknown_landmark":
                raise
            res.update(why=e.code, detail=e.detail)
        except BridgeError:
            res["why"] = "link_error"
        finally:
            try:
                if self.br and not self.br.error:
                    self.br.send("STOP")
            except BridgeError:
                pass
            finally:
                try:
                    self._saving("approach_object", False)
                    self._find_release("find_ball_end")
                finally:
                    with self.beh_lock:
                        self.beh = None
                    self.motion_end_t = self.clock.ms()
                    self.motion_lock.release()
        res["pivot_count"] = len(res["pivots"])
        res["total_pivot_deg"] = round(sum(abs(p["turned_deg"] or 0) for p in res["pivots"]), 1)
        res["elapsed_ms"] = self.clock.ms() - t0
        res["tier0"] = self.tier0_count - tier0_0
        if beh["cancel"] and not res.get("docked"):
            res.update(why="stopped", stopped_by=beh["cancel"])
        elif beh["cancel"]:
            res["stopped_by"] = beh["cancel"]       # in the celebration: still docked
        self.clog_line("find_ball", "end", landmark=res.get("landmark", landmark), why=res["why"],
                       looks=len(res["looks"]), pivots=res["pivot_count"], pivot_deg=res["total_pivot_deg"],
                       creep_mm=res["creep_mm"], dock_gap_mm=res["dock_gap_mm"], elapsed_ms=res["elapsed_ms"])
        return res

    def _find_turn(self, beh, degrees, back_ok=True):
        """One find_ball pivot at navigation.yaml pivot_preset (creep). With the ToF under that pivot's Tier 0
        threshold (or turn_clear_mm()) it backs up just enough first, once, as navigation does; back_ok False (the
        celebration, docked at the ball) never backs up: the turn is refused instead."""
        if why := self._beh_why(beh):
            return why
        degrees = round(degrees)
        if not degrees:
            return None
        preset = navigation.load()["pivot_preset"]
        self._can_move(None)
        thr = max(self._pivot_ctl().pivot_t0(preset), turn_clear_mm())
        tof = self._tof()
        if not tof or tof["age_ms"] > gototag.TOF_FRESH_MS:
            raise ToolError("not_safe_to_move", "no fresh ToF frame")
        near = min(tof["l"], tof["c"], tof["r"])
        if near < thr and not back_ok:
            raise ToolError("not_safe_to_move", f"ToF reads {near} mm, a {preset} pivot needs {round(thr)}")
        backs = 0
        while near < thr:
            # enough in one go, one more if it came up short (as _semantic_face)
            if backs >= gohome.PRE_BACKS_MAX:
                raise ToolError("not_safe_to_move", f"still too near to pivot after {backs} back-ups")
            mm = int(gohome.pivot_back_mm(thr, near))
            self.clog_line(beh["name"], "back", back=mm, back_why="pivot_clear", tof_min=near, t0_pivot=round(thr),
                           **({"again": backs} if backs else {}))
            _, why = self._beh_move(beh, f"DRIVE {-mm} creep", 6)
            if why:
                return why
            backs += 1
            self.stop.wait(APPROACH_SETTLE_S)
            tof = self._tof()
            if not tof:
                raise ToolError("not_safe_to_move", "no fresh ToF frame after the back-up")
            near = min(tof["l"], tof["c"], tof["r"])
        _, why = self._beh_move(beh, f"TURN {degrees} {preset}", abs(degrees) / 20 + 6)
        self.stop.wait(APPROACH_SETTLE_S)
        return why or self._beh_why(beh)

    def _find_look(self, beh, cfg, res, where, wait_s=None, since=None, track=None):
        """A look that ends at the first sighting (within APPROACH_EXPECT_DEG of the axis when facing the ball):
        (t, obj) or None. since: frames from then count (the settle after a pivot)."""
        facing = where in ("facing", "last_bearing")
        seen = self._wait_object(findball.LABEL, wait_s or cfg["look_s"], self.clock.ms() if since is None else since,
                                 max_bearing=APPROACH_EXPECT_DEG if facing else None, owner=beh)
        res["looks"].append({"where": where, "seen": seen[1] is not None})
        if seen[1] is not None:
            pose = self._gh_odo()
            self._find_track(beh, *seen, pose=pose)
            if track is not None:
                track.see(pose, seen[1], seen[0])
            return seen
        return None

    def _find_search_look(self, beh, cfg, res, where, since, track):
        """One still look of the search: every frame with a ball from since (the end of the pivot before it) for
        look_s. The best ball of the look (robot/findball.py look_best) with its odometry-frame bearing, or None."""
        pose = self._gh_odo()
        if pose is None:
            raise BridgeError("no ST for the look")
        self.stop.wait(cfg["look_s"])
        with self.obj_lock:
            frames = [f for f in self.obj_frames if f[0] > since]
        hits = [(t, o) for t, objs in frames for o in objs if o.cls == findball.LABEL]
        best = findball.look_best(hits, pose)
        look = {"where": where, "seen": best is not None}
        if best is not None:
            look.update(frames=best["frames"], conf=round(best["conf"], 2), world_deg=round(best["world"], 1))
            o = best["obj"]
            if o.level is False:
                look["level"] = False
            best["pose"] = pose
            best["range"] = findball.range_mm(o)
        res["looks"].append(look)
        self.clog_line("find_ball", "look", where=where, frames=len(frames), ball_frames=len(hits),
                       **({} if best is None else {"brg": f"{best['obj'].bearing_deg:+.1f}", "n": best["frames"],
                                                   "conf": round(best["conf"], 2), "range": best["range"]}))
        return best

    def _find_track(self, beh, t, obj, pose=None):
        """The graph sighting's fix from a sighting: pose, the car's still pose, else the pose at the frame's time."""
        pose = pose or self.pose_at(t)
        if pose is not None:
            bearing = objects.wrap(pose[2] + obj.bearing_deg)
            d = findball.range_mm(obj)
            xy = approach.tag_xy(pose, d, obj.bearing_deg) if d is not None else None
            old = beh.get("ball_fix")
            if xy is not None or old is None or old[2] is None:    # a sighting without a range keeps the last one with
                beh["ball_fix"] = (t, bearing, xy, obj.conf)

    def _record_ball_sighting(self, fix, session):
        if fix is None or fix[2] is None or self.pose_src == "none":
            return False
        t, _, xy, conf = fix
        with self.map_lock:
            store = housegraph.Store(self.state_dir)
            graph = store.load()
            if graph is None or graph.get("session") != session:
                return False
            nearest = min(navigation.landmarks(graph),
                          key=lambda lm: math.dist(xy, (lm["x_mm"], lm["y_mm"])), default=None)
            place = min(graph["places"], key=lambda p: math.dist(xy, p["pose"][:2]), default=None)
            graph.setdefault("ball_sightings", []).append({
                "t": t, "time": housegraph.now_iso(), "x_mm": round(xy[0]), "y_mm": round(xy[1]),
                "conf": round(conf, 3), "nearest_landmark": nearest and nearest["id"], "place": place and place["id"],
            })
            graph, _ = store.write(graph)
        self.event("ball_sighting", version=graph["version"], t_seen=t)
        return True

    def _find_level(self, beh, cfg, res, seen):
        """The ball seen with the car not level (its ground-plane and size ranges disagree, robot/vision.py fuse), so
        no camera range is trusted: one creep straight on (level_creep_mm, off the edge onto one surface) and a look.
        Returns the new sighting, or a why: 'not_level' when it still disagrees, 'lost' when the ball is gone."""
        res["looks"][-1]["level"] = False
        o = seen[1]
        self.clog_line("find_ball", "not_level", brg=f"{o.bearing_deg:+.1f}", note=o.note)
        mm = int(cfg["level_creep_mm"])
        self._can_move(None)
        evt, why = self._beh_move(beh, f"DRIVE {mm} creep", 2 * mm / gototag.CREEP_MM_S + 3)
        res["level_creep_mm"] = round(evt.get("dist", 0) or 0) if evt else 0
        if why:
            return why
        self.stop.wait(APPROACH_SETTLE_S)
        seen = self._find_look(beh, cfg, res, "after_level_creep")
        if not seen:
            return self._beh_why(beh) or "lost"
        if seen[1].level is False:
            res["looks"][-1]["level"] = False
            return "not_level"
        return seen

    def _find_line_blocked(self, cfg, seen, track):
        """(the ToF hit in the car's corridor nearer than the ball, as (ahead, left) of the front centre, or None;
        the ball's gap from the front tyres, or None). findball.line_blocker on a fresh GRID."""
        pose = self._gh_odo()
        radius = objects.radius_mm(findball.LABEL)
        d = findball.range_mm(seen[1])
        if d is not None:
            gap, brg = d - radius - wheels.camera_to_front_mm(), seen[1].bearing_deg
        else:
            pred = track.predict(pose, radius, wheels.camera_to_front_mm())
            if pred is None:
                return None, None
            gap, brg = pred
        cam = gap + radius + wheels.camera_to_front_mm()
        bx = cam * math.cos(math.radians(brg)) - wheels.camera_to_front_mm()
        by = cam * math.sin(math.radians(brg))
        grid = self._gh_grid()
        if grid is None:
            return None, gap
        half = car.half_width_mm() + gohome.load()["side_margin_mm"]
        return findball.line_blocker(obstacles.columns(grid), bx, by, half, cfg["line_block_tol_mm"]), gap

    def _find_clear_line(self, beh, cfg, res, seen, track):
        """Before the approach: the line to the ball clear in the ToF, else go round to it with go_home's avoidance
        (a reactive drive with the ball's floor position as the goal, ending reposition_gap_mm from it), face it where
        the track has it and look again; at most reposition_max times, then the approach as before (Tier 0 is the
        backstop). The new sighting, or a why. Run 20261123-090000-demo fireplace: parked right of the stone pillar,
        the ToF read 731 and 673 mm on the line to a ball 1712 mm out; the straight approach met Tier 0, twice."""
        settle_ms = int(APPROACH_SETTLE_S * 1000)
        radius = objects.radius_mm(findball.LABEL)
        res.setdefault("repositions", [])
        for n in range(int(cfg["reposition_max"]) + 1):
            hit, gap = self._find_line_blocked(cfg, seen, track)
            res["line"] = {"blocked": hit is not None, "gap_mm": None if gap is None else round(gap),
                           "hit": None if hit is None else list(hit)}
            if hit is None:
                return seen
            self.clog_line("find_ball", "line_blocked", n=n, gap=round(gap), hit=f"{hit[0]},{hit[1]}")
            if n >= cfg["reposition_max"] or gap <= cfg["reposition_gap_mm"] or track.xy is None:
                self.clog_line("find_ball", "line_go", n=n, note="approach_as_before")
                return seen
            pose = self._gh_odo()
            if pose is None:
                return "link_error"
            ncfg = navigation.load()
            tol = cfg["reposition_gap_mm"] + wheels.front_mm() + radius
            vmax = min(self.max_speed, gohome.PRESET_MM_S[ncfg["near_preset"]])
            goal = tuple(track.xy)
            drive = self._reactive_drive(beh, goal, vmax, ncfg, "direct", [pose[:2], goal], tol, final=True)
            res["repositions"].append({k: drive.get(k) for k in ("why", "distance_driven_mm", "tier0")})
            if why := self._beh_why(beh):
                return why
            if not drive["arrived"] and drive["why"] not in ("lost_route", "no_progress"):
                return drive["why"]
            pose = self._gh_odo()
            if pose is None:
                return "link_error"
            rel = findball.face_deg({"xy": track.xy}, pose)
            if abs(rel) > FIND_FACE_TOL_DEG:
                if why := self._find_turn(beh, rel):
                    return why
            seen = self._find_look(beh, cfg, res, "after_reposition", 2 * cfg["look_s"],
                                   self.clock.ms() - settle_ms + 50, track)
            if why := self._beh_why(beh):
                return why
            if not seen:
                return "lost"
        return seen

    def _wiggle_deg(self, cfg):
        """The celebration's angle (2026-11-23 room divider: a tyre touched the divider in the wiggle; the corners
        sweep sideways where the ToF cannot see): wiggle_deg, half of it, then wiggle_min_deg, the first whose sweep
        both ways clears the ToF (a fresh look, every column) and the map's kept landmarks beside the car (within
        wiggle_landmark_mm of the rear axle, no further ahead than the front tyres) (go_home's sweep check, its margin
        at least wiggle_margin_mm). (degrees, None), or (0, the
        blocking point)."""
        hello = self.br.hello[1] if self.br.hello else {}
        ghcfg = gohome.load()
        ghcfg["spin_margin_mm"] = max(ghcfg["spin_margin_mm"], cfg["wiggle_margin_mm"])
        ctl = gohome.GoHome(ghcfg, vmax=self.max_speed,
                            t0_latency_ms=int(hello.get("t0lat", gohome.T0_LATENCY_MS_OLD)))
        if not self._gh_look(ctl):
            return 0, "no_tof"
        pose = self._gh_odo(fresh=False)
        pts = [tuple(q[:2]) for q in ctl.mem.points()]
        try:
            graph = housegraph.Store(self.state_dir).load()
            if graph:
                # beside the car only: ahead of the front tyres the ToF sees for itself (and a target's own map point,
                # often just past the ball, is not something beside the car)
                h = math.radians(pose[2])
                pts += [navigation.xy(lm) for lm in navigation.landmarks(graph)
                        if math.dist(pose[:2], navigation.xy(lm)) <= cfg["wiggle_landmark_mm"]
                        and (lm["x_mm"] - pose[0]) * math.cos(h) + (lm["y_mm"] - pose[1]) * math.sin(h)
                        <= wheels.front_mm()]
        except (OSError, ValueError, KeyError):
            pass
        preset = navigation.load()["pivot_preset"]
        blk = None
        for a in (cfg["wiggle_deg"], cfg["wiggle_deg"] / 2, cfg["wiggle_min_deg"]):
            if a < cfg["wiggle_min_deg"]:
                continue
            blk = ctl.sweep_block(pose, a, pts, preset) or ctl.sweep_block(pose, -a, pts, preset)
            if blk is None:
                return int(round(a)), None
        return 0, blk

    def _find_watch(self, beh, cfg, res):
        """on_plan for _go_semantic: the eye on the way (findball.Watch). A steady ball with the car in the target's
        zone, or within watch_radius_mm of it, ends the drive (abort ball_seen) and the search starts there. Run
        20261123-090000-demo island: the ball in view at 0.8 for 30 s on the tile beside the route, the car drove past
        it to the viewpoint and stopped dead_end."""
        def on_plan(graph, landmark, plan):
            target = navigation.xy(landmark)
            zones = {landmark['zone']} if landmark.get('zone') else navigation.zones_at(graph, target)

            def near(pose):
                return (math.dist(pose[:2], target) <= cfg['watch_radius_mm']
                        or bool(zones and navigation.zones_at(graph, pose) & zones))

            def fire(t, obj, pose):
                with self.beh_lock:
                    if beh['abort'] or beh['cancel']:
                        return
                    beh['abort'] = 'ball_seen'
                res['watch'] = {'t': t, 'pose': [round(v) for v in pose], 'brg': round(obj.bearing_deg, 1),
                                'conf': round(obj.conf, 2), 'range': None if findball.range_mm(obj) is None
                                else round(findball.range_mm(obj)),
                                'landmark_mm': round(math.dist(pose[:2], target))}
                self.clog_line('find_ball', 'watch', pose=f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.0f}",
                               brg=f"{obj.bearing_deg:+.1f}", conf=round(obj.conf, 2), range=res['watch']['range'],
                               landmark_mm=res['watch']['landmark_mm'])
            self.ball_watch = findball.Watch(cfg, near, fire)
        return on_plan

    def _run_find_ball(self, beh, landmark, cfg, res):
        beh['on_plan'] = self._find_watch(beh, cfg, res)
        beh["phase"] = "drive"                  # op activity: the voice remote's label (robot/runlabels.py)
        try:
            nav = self._go_semantic(landmark, None, owner=beh, find=True)
        finally:
            self.ball_watch = None
            beh.pop('on_plan', None)
        target = nav["landmark"]
        res["landmark"] = target["id"]
        diverted = nav["why"] == "ball_seen"
        if diverted:
            with self.beh_lock:
                if beh["abort"] == "ball_seen":
                    beh["abort"] = None
            res["diverted"] = True
            self.stop.wait(APPROACH_SETTLE_S)
        elif not nav["arrived"]:
            return nav["why"]
        if why := self._beh_why(beh):
            return why

        beh["find_pivots"] = res["pivots"]
        beh["phase"] = "search"
        pose = self._gh_odo()
        if pose is None:
            return "link_error"
        heading = pose[2] if diverted else nav["end_pose"][2]
        track = findball.BallTrack()
        settle_ms = int(APPROACH_SETTLE_S * 1000)
        # 1. the search (2026-11-22): ahead, left and right at creep, every one of them, then the best sighting. Run
        # 20261122-090000-demo committed to the first look that saw the ball, and a 1.0 s look from after the settle
        # missed a flickering one (piano try 3: seen 160 ms before the window and 230 ms after it). Stopped on the way
        # by the watch: the ball is in view, so the look ahead (from the stop) alone when it sees it
        cands = []
        best = self._find_search_look(beh, cfg, res, "watch" if diverted else "ahead",
                                      self.clock.ms() - settle_ms, track)
        cands += [best] if best else []
        for where, offset in (() if diverted and cands else (("left", cfg["look_deg"]), ("right", -cfg["look_deg"]))):
            if why := self._beh_why(beh):
                return why
            pose = self._gh_odo()
            if pose is None:
                return "link_error"
            if why := self._find_turn(beh, objects.wrap(heading + offset - pose[2])):
                return why
            best = self._find_search_look(beh, cfg, res, where, self.clock.ms() - settle_ms + 50, track)
            cands += [best] if best else []
        if why := self._beh_why(beh):
            return why

        if not cands and not diverted and nav["end_lens_distance_mm"] > cfg["detect_range_mm"]:
            pose = self._gh_odo()
            if pose is None:
                return "link_error"
            if why := self._find_turn(beh, objects.wrap(heading - pose[2])):
                return why
            pose = self._gh_odo()
            if pose is None:
                return "link_error"
            raw, cap = findball.creep_targets(pose, (target["x_mm"], target["y_mm"]), cfg["detect_range_mm"])
            self._can_move(None)
            tof = self._tof()
            cap = min(cap, DRIVE_MAX_MM)
            if cap and tof is not None and tof["c"] > raw:
                evt, why = self._beh_move(beh, f"UNTIL {raw} creep {cap}", 2 * cap / gototag.CREEP_MM_S + 3)
                res["creep_mm"] = round(evt.get("dist", 0) or 0) if evt else 0
                if why:
                    return why
                self.stop.wait(APPROACH_SETTLE_S)
            best = self._find_search_look(beh, cfg, res, "ahead_after_creep", self.clock.ms() - settle_ms + 50, track)
            cands += [best] if best else []
        if why := self._beh_why(beh):
            return why
        best = findball.best_sighting(cands)
        if best is None:
            return "not_found"
        res["best_look"] = next((look["where"] for look in res["looks"]
                                 if look.get("world_deg") == round(best["world"], 1)), None)
        track.see(best["pose"], best["obj"], best["t"])
        self._find_track(beh, best["t"], best["obj"], pose=best["pose"])

        # 2. face it and see it there (a look that ends at the first sighting near the axis)
        pose = self._gh_odo()
        if pose is None:
            return "link_error"
        rel = findball.face_deg(best, pose)
        if abs(rel) > FIND_FACE_TOL_DEG:
            if why := self._find_turn(beh, rel):
                return why
        seen = self._find_look(beh, cfg, res, "facing", 2 * cfg["look_s"], self.clock.ms() - settle_ms + 50, track)
        if why := self._beh_why(beh):
            return why
        if not seen:
            return "lost"
        if seen[1].level is False:
            seen = self._find_level(beh, cfg, res, seen)
            if isinstance(seen, str):
                return seen
            track.see(self._gh_odo(), seen[1], seen[0])

        # 2b. a clear line to it (2026-11-23 fireplace: the pillar's corner on the line, Tier 0 twice): blocked, go
        # round with go_home's avoidance to reposition_gap_mm from it, face it, look, and check again
        seen = self._find_clear_line(beh, cfg, res, seen, track)
        if isinstance(seen, str):
            return seen

        # 3. the approach; lost on the way: face the ball's last position, and a look there that sees it resumes it
        res["found"] = True
        res["resumed"] = 0
        beh["phase"] = "dock"
        while True:
            dock = self._run_approach(findball.LABEL, findball.LABEL, owner=beh, sighting=seen, track=track)
            res.update({k: dock[k] for k in ("frame", "frame_error") if k in dock})
            res["approach"] = {k: dock.get(k) for k in ("why", "detail", "measured", "gap_src", "phases")}
            if why := self._beh_why(beh):
                return why
            if dock["why"] != "lost":
                break
            pose = self._gh_odo()
            fix = beh.get("ball_fix")
            if pose is None:
                return "link_error"
            if track.xy is not None:            # its floor position, about the rear axle
                bearing = findball.face_deg({"xy": track.xy}, pose)
            elif fix:
                bearing = objects.wrap(fix[1] - pose[2])
            else:
                return "lost"
            try:
                res["recheck_why"] = self._find_turn(beh, bearing)
            except ToolError as e:
                res["recheck_why"] = e.code
            if res["recheck_why"] is not None:
                return self._beh_why(beh) or "lost"
            seen = self._find_look(beh, cfg, res, "last_bearing", 2 * cfg["look_s"],
                                   self.clock.ms() - settle_ms + 50, track)
            if why := self._beh_why(beh):
                return why
            if not seen or res["resumed"] >= FIND_RESUMES:
                return "lost"
            res["resumed"] += 1
            self.clog_line("find_ball", "resume", n=res["resumed"], brg=f"{seen[1].bearing_deg:+.1f}")
        if not dock["arrived"]:
            return dock["why"]
        res["dock_gap_mm"] = dock["gap_mm"]
        if abs(dock["gap_mm"] - APPROACH_STANDOFF_MM) > cfg["dock_tol_mm"]:
            return "dock_gap_outside_target"

        try:
            res["sighting_written"] = self._record_ball_sighting(beh.get("ball_fix"), nav["graph_session"])
        except OSError as e:
            self.event("ball_sighting_failed", detail=str(e))
        # the celebration: the found chime and words (voice.py), and a short wiggle about the docking heading. Docked
        # is docked: a wiggle cut short (2026-11-22: EVT TIMEOUT with two wheels on a rug, turned 28 of 40 deg) or
        # stopped is reported in celebration, never as the result
        self.event("ball_found")
        res["docked"] = True
        try:
            wiggle, blk = self._wiggle_deg(cfg)
            res["wiggle_deg"] = wiggle
            if not wiggle:
                # not clearly free: no wiggle (the chime and the words still play)
                res["celebration"] = "no_room"
                self.clog_line("find_ball", "wiggle_skipped", blk=blk if isinstance(blk, str) else
                               f"{blk[0]:.0f},{blk[1]:.0f}")
            else:
                if wiggle != cfg["wiggle_deg"]:
                    self.clog_line("find_ball", "wiggle_small", deg=wiggle)
                for angle in (wiggle, -2 * wiggle, wiggle):
                    if why := self._find_turn(beh, angle, back_ok=False):
                        res["celebration"] = why
                        break
                else:
                    res["celebration"] = "wiggle" if wiggle == cfg["wiggle_deg"] else "wiggle_small"
        except (ToolError, BridgeError) as e:
            res["celebration"] = getattr(e, "code", "link_error")
        with self.beh_lock:
            beh["abort"] = None
        return "docked"

    def op_approach_object(self, label):
        """Drive up to an object YOLO sees (or the last scan found) and stop with the front tyres
        APPROACH_STANDOFF_MM from its near side, centred on it. Blocks until the car stops."""
        cls = objects.canonical(label)
        if cls is None:
            raise ValueError(f"{label!r} is not something the detector knows: COCO classes only, such as orange, "
                             "apple, banana, sports ball, cup, bottle")
        self._need_objects()
        self._can_move(None)        # the target may be the nearest thing: Tier 0 and the DOCK final guard the end
        if not self.motion_lock.acquire(blocking=False):
            raise ToolError("busy", "another move is running")
        self._find_hold_on("approach_object")
        try:
            return self._run_approach(cls, label)
        finally:
            self._find_release("approach_end")
            self._saving("approach_object", False)
            with self.beh_lock:
                self.beh = None
            self.motion_end_t = self.clock.ms()
            self.motion_lock.release()

    def _run_approach(self, cls, label, owner=None, sighting=None, track=None):
        """track: robot/findball.py BallTrack (find_ball's, carried over from its looks), else a new one. Every sighting
        with a range moves it; a sighting without one still steers (the gap from dead reckoning), and the measuring
        point falls back on it when no frame there has a range (2026-11-22)."""
        br = self._br()
        track = track if track is not None else findball.BallTrack()
        rng = findball.range_mm if cls == findball.LABEL else objects.floor_mm
        t0 = self.clock.ms()
        name = "approach_object"
        beh = owner if owner is not None else {
            "name": name, "seqs": set(), "abort": None, "cancel": None, "face": False}
        with self.beh_lock:
            self.beh = beh
        self.event("behavior_start", name=name, label=cls)
        self._saving("approach_object", self.save_frames)
        res = {"arrived": False, "label": cls, "standoff_mm": APPROACH_STANDOFF_MM}
        phases = []

        def seen(t, o, pose=None):
            pose = pose if pose is not None else self.pose_at(t)
            if owner is not None:
                self._find_track(owner, t, o, pose=pose)
            track.see(pose, o, t)

        def end(why, **kw):
            res.update(why=why, **kw)
            res["arrived"] = why == "arrived"
            res["phases"] = phases
            res["elapsed_ms"] = self.clock.ms() - t0
            if any(p in phases for p in ("drive", "turn", "centre", "final")) and br and not br.error:
                try:
                    br.send("STOP")
                except BridgeError:
                    pass
            self.clog_line(name, "end", why=why, gap=res.get("gap_mm"), offset=res.get("offset_mm"),
                           elapsed_ms=res["elapsed_ms"])
            self.event("behavior_end", name=name, result="done" if why == "arrived" else why,
                       gap_mm=res.get("gap_mm"))
            self._nav(nav_state="idle", last_action={"tool": name, "args": {"label": cls}, "result": why})
            return res

        try:
            # 1. where it is: in view now, else the last scan
            t_seen, obj = sighting or self._newest(cls, self.clock.ms() - OBJ_VISIBLE_MS)
            if obj is not None:
                rel, source = obj.bearing_deg, "view"
            else:
                cands = [o for o in (self.last_scan or {}).get("objects", []) if o["label"] == cls]
                if not cands:
                    return end("not_found", detail=f"no {cls} in view" + (" or in the last scan" if self.last_scan
                                                                            else "; no scan yet"))
                _, st = self._st()
                c0 = cands[0]
                if st is not None and c0.get("x_mm") is not None:       # from where the car is now
                    b = math.degrees(math.atan2(c0["y_mm"] - st.get("y", 0), c0["x_mm"] - st["x"]))
                else:
                    b = c0["bearing_deg"]
                rel, source = objects.wrap(b - (st or {}).get("h", 0.0)), "scan"
            res["found_in"], res["start_bearing_deg"] = source, round(rel, 1)
            self.clog_line(name, "start", label=cls, source=source, brg=f"{rel:+.1f}",
                           gap=None if obj is None else objects.gap_mm(obj))
            # 2. face it: one gyro TURN when it is far off the axis (about the rear axle: findball.axle_turn_deg)
            if abs(rel) > APPROACH_TURN_FIRST_DEG:
                if obj is not None:
                    rel = findball.axle_turn_deg(rel, rng(obj))
                phases.append("turn")
                if owner is not None:           # find_ball: its pivots at navigation's pivot_preset (creep)
                    self._can_move(turn_clear_mm(), at_least=True)
                turn_preset = navigation.load()["pivot_preset"] if owner is not None else "slow"
                e, why = self._beh_move(beh, f"TURN {int(round(rel))} {turn_preset}", 12 if turn_preset == "slow" else
                                        abs(rel) / 20 + 6)
                if why:
                    return end(why, detail=f"the turn toward it ended early ({e and e.get('kind')})")
                rel = 0.0
            # 3. see it ahead
            t_seen, obj = self._wait_object(cls, APPROACH_FIND_S, self.clock.ms() - 50 if phases else None,
                                            max_bearing=abs(rel) + APPROACH_EXPECT_DEG, owner=owner)
            if owner is not None and (why := self._beh_why(owner)):
                return end(why)
            if obj is None:
                return end("lost" if source == "view" else "not_found",
                           detail=f"no {cls} ahead after {'the turn' if phases else 'looking again'}")
            pose0 = self._gh_odo()
            seen(t_seen, obj, pose0)
            d0 = rng(obj)
            gap0 = None if d0 is None else d0 - objects.radius_mm(cls) - wheels.camera_to_front_mm()
            if gap0 is None:            # seen without a range: where the track has it
                pred = track.predict(pose0, objects.radius_mm(cls), wheels.camera_to_front_mm())
                gap0 = None if pred is None else pred[0]
                res["start_gap_src"] = "track" if pred is not None else None
            res["start_gap_mm"] = None if gap0 is None else round(gap0)
            res["start_dist_src"] = obj.dist_src
            hint = obj.bearing_deg
            # 4. drive on the box's bearing with the go_to_tag speed ramp, down to the measuring point
            if gap0 is None or gap0 > APPROACH_MEASURE_GAP_MM + gototag.ARRIVE_TOL_MM:
                phases.append("drive")
                ctl = gototag.GoToTag(-1, APPROACH_MEASURE_GAP_MM, self.clock.ms(), vmax=self.max_speed,
                                      lost_ms=APPROACH_LOST_MS)
                if gap0 is not None:
                    ctl.gap, ctl.bearing, ctl.seen_t = gap0, obj.bearing_deg, None
                nxt = time.monotonic()
                while True:
                    why = self._beh_why(beh)
                    if why:
                        return end("blocked" if why == "tier0" else why)
                    br.send("STATUS")           # an ST every tick: the pose at each frame, for the track
                    now = self.clock.ms()
                    t, o = self._newest(cls, None, ctl.bearing)
                    s, norange = None, False
                    if o is not None:
                        seen(t, o)
                        d = rng(o)
                        if d is not None:
                            near = d - objects.radius_mm(cls)
                        elif (pred := track.predict(self.pose_at(t), objects.radius_mm(cls),
                                                    wheels.camera_to_front_mm())) is not None:
                            # seen without a range: steer on it, the gap from the track and the encoders' pose at
                            # the frame (re-basing on the commanded speed stalled the gap: the 2026-11-22 sim)
                            near = pred[0] + wheels.camera_to_front_mm()
                            norange = True
                        elif ctl.gap is not None:   # no track: dead reckoning
                            near = ctl.gap + ctl.v * max(0, now - t) / 1000 + wheels.camera_to_front_mm()
                            norange = True
                        else:
                            near = None
                        if near is not None:
                            s = gototag.Sighting(t, -1, near, o.bearing_deg, near)
                    dec = ctl.step(now, s, self._tof())
                    self.clog_line(name, "tick", **dec.log_fields(), **({"norange": 1} if norange else {}))
                    if dec.action == "vel":
                        if self._beh_send(beh, f"VEL {dec.vl} {dec.vr} {gototag.VEL_MS}") is None:
                            continue
                    else:
                        if dec.why == "tag_lost":
                            return end("lost", detail=f"lost sight of the {cls} on the way")
                        if dec.why == "timeout":
                            return end("timeout")
                        break                   # arrived at the measuring point (or already nearer)
                    nxt += gototag.PERIOD_MS / 1000
                    self.stop.wait(max(0.0, nxt - time.monotonic()))
                br.send("STOP")
                res["max_speed_mm_s"] = round(ctl.max_v)
                hint = ctl.bearing if ctl.bearing is not None else 0.0
            # 5. stop, re-measure (the ball being followed: nearest the bearing it was followed on), centre
            self.stop.wait(APPROACH_SETTLE_S)
            m = self._measure(cls, APPROACH_MEASURE_S, owner=owner, near_bearing=hint, track=track)
            if m is None:
                return end("lost", detail=f"the {cls} was not in view at the measuring point, and no earlier range")
            turn = findball.axle_turn_deg(m["bearing"], m["gap"] + objects.radius_mm(cls) + wheels.camera_to_front_mm())
            if abs(m["bearing"]) > APPROACH_CENTRE_DEG and int(round(turn)) != 0:
                phases.append("centre")
                if owner is not None:
                    self._can_move(turn_clear_mm(), at_least=True)
                e, why = self._beh_move(beh, f"TURN {int(round(turn))} creep", 8)
                if why:
                    return end(why, detail="the centring turn ended early")
                self.stop.wait(APPROACH_SETTLE_S)
                m2 = self._measure(cls, APPROACH_MEASURE_S, owner=owner, track=track)
                if owner is not None and m2 is None:
                    return end("lost", detail="the ball disappeared after centring")
                m = m2 or m
            res["measured"] = {"gap_mm": round(m["gap"]), "bearing_deg": round(m["bearing"], 1), "frames": m["n"],
                               "gap_src": m["gap_src"]}
            self.clog_line(name, "measured", gap=round(m["gap"]), brg=f"{m['bearing']:+.1f}", n=m["n"],
                           n_gap=m["n_gap"], src=m["gap_src"])
            if owner is not None and self.vision is not None:
                # find_ball's frame for the floor sheet (ball in the middle third: yes or no): the last still view
                # with the ball in sight. Docked, the ball is under the camera's view (no floor nearer than ~24 cm).
                self.motion_end_t = self.clock.ms()
                try:
                    res["frame"] = self.op_capture()["path"]
                except ToolError as e:
                    res["frame_error"] = e.detail
            if owner is not None and (why := self._beh_why(beh)):
                return end(why)
            # 6. the blind final on the encoders (DOCK: Tier 0 at 80 mm for this one command, creep only)
            rem = m["gap"] - APPROACH_STANDOFF_MM
            tof = self._tof()
            if tof and tof["age_ms"] <= gototag.TOF_FRESH_MS:
                tg = tofcal.correct(tof["c"]) - wheels.tof_setback_mm()
                if tg < m["gap"] - APPROACH_BLOCK_TOL_MM:
                    return end("blocked", detail=f"the distance sensor sees something {round(tg)} mm ahead, nearer "
                               f"than the {cls} ({round(m['gap'])} mm)")
            if rem > APPROACH_BLIND_MAX_MM:
                return end("lost", detail=f"the {cls} measured {round(m['gap'])} mm away, too far for the blind final")
            dock = None
            if rem >= gototag.DOCK_MIN_MM:
                phases.append("final")
                dec = gototag.Decision("dock", "dock", gap_mm=m["gap"], rem_mm=rem,
                                       center_mm=int(round(tofcal.raw_for(APPROACH_STANDOFF_MM
                                                                          + wheels.tof_setback_mm()))),
                                       max_mm=int(round(rem)))
                why, dock = self._dock_final(br, beh, dec, name, cls)
                if why != "arrived":
                    return end("blocked" if why == "tier0" else why, dock=dock)
            gap = m["gap"] - (dock.get("dist") or 0 if dock else 0)
            src = "odometry"
            if dock and dock.get("until_why") == "tof":
                gap, src = tofcal.correct(dock.get("center_mm")) - wheels.tof_setback_mm(), "tof"
            return end("arrived", gap_mm=round(gap), gap_src=src,
                       offset_mm=round(m["gap"] * math.tan(math.radians(m["bearing"]))) if abs(m["bearing"]) <= APPROACH_CENTRE_DEG else None,
                       **({"dock": dock} if dock else {}))
        except BridgeError:
            return end("link_error")

    # ---------------- teleop: the phone joystick (semantic stage 3, robot/teleop.py, pi/tools/joystick.py) ----------
    # One session at a time, owned by the page that started it. While it runs it holds the motion lock and is the
    # running behaviour (status behavior "teleop"); every other motion op is refused with teleop_active. The page sends
    # the stick (teleop_stick) 10 to 20 times a second; a thread here ticks every tick_ms: the dead-man, the slew, a VEL
    # when the command changes (at least every TELEOP_VEL_REPEAT_MS while moving), each VEL lasting vel_ms. Stops:
    # release (centred, sent at once from the stick op), deadman, before_back, back_cancel, tier0 / stall /
    # esp32_timeout (the serial reader already sent STOP), then the session's end: stopped (a stop op), end (the page),
    # idle, taken_over, latched, shutdown, link_error, internal_error. Every one is a teleop_stop line in robotd.log and
    # an event=stop line in controller.log. Any stop but release disarms: the stick must come back to the centre
    # before the car moves again. The session ends with STOP whatever ended it.
    def _tp_age_s(self, tp):
        return round(time.monotonic() - tp["t_mono"])

    def _tp_brief(self):
        tp = self.tp
        if tp is None or tp["end"] is not None:
            return None
        return {"session": tp["id"], "mode": tp["ctl"].mode if tp["back_cmd"] is None else "back", "armed": tp["armed"],
                "speed": tp["speed"], "stick_age_ms": round((time.monotonic() - tp["stick"]["t"]) * 1000)}

    @staticmethod
    def _owner(owner):
        if not isinstance(owner, str) or not 1 <= len(owner) <= 64 or not owner.replace("-", "").isalnum():
            raise ValueError("owner must be the page's id: 1 to 64 letters, digits or dashes")
        return owner

    @staticmethod
    def _stick_num(v, name):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not -1.5 <= v <= 1.5:
            raise ValueError(f"{name} must be a number from -1 to 1")
        return max(-1.0, min(1.0, float(v)))

    def op_teleop_start(self, owner, speed=None, takeover=False):
        """Start driving by hand from the joystick page. Refused while another move or behaviour runs (stop it first)
        and while another page drives (unless takeover). Returns the teleop state. The car does not move until the
        stick has been centred once."""
        owner = self._owner(owner)
        try:
            cfg = teleop.load()
        except ValueError as e:
            raise ToolError("bad_config", str(e)) from None
        speed = cfg["speed_default"] if speed is None else speed
        vcap = teleop.speed_of(speed, self.max_speed)
        with self.tp_lock:
            cur = self.tp
            if cur is not None and cur["end"] is None:
                if cur["owner"] == owner:
                    return self._tp_state(owner)
                if not takeover:
                    raise ToolError("teleop_active", f"another joystick page is driving (session {cur['id']}, "
                                    f"{self._tp_age_s(cur)} s): take over, or end it there")
                self._tp_request_end(cur, "taken_over")
            if self.beh is not None and self.beh["name"] != "teleop":
                raise ToolError("busy", f"{self.beh['name']} is running: stop it first (STOP), then start the "
                                "joystick")
            self._can_move(None)
            if not self.motion_lock.acquire(blocking=False):
                raise ToolError("busy", "another move is running: stop it first (STOP), then start the joystick")
            try:
                self.tp_n += 1
                now = time.monotonic()
                beh = {"name": "teleop", "seqs": set(), "abort": None, "cancel": None}
                tp = {"id": f"tp{self.tp_n}", "owner": owner, "cfg": cfg, "speed": speed, "vcap": vcap,
                      "ctl": teleop.Teleop(cfg, vcap), "beh": beh, "lock": threading.RLock(), "end": None,
                      "t_mono": now, "t0": self.clock.ms(), "stick": {"x": 0.0, "y": 0.0, "seq": 0, "t": now},
                      "armed": False, "back_cmd": None, "back_mm": None, "seqq": collections.deque(maxlen=TELEOP_SEQS_KEEP),
                      "stops": collections.Counter(), "tier0": 0, "last_tier0": None, "last_stop": None, "backs": 0,
                      "max_v": 0, "hshift": 0.0, "result": None, "ticks": 0, "updates": 0, "stale": 0,
                      "st_until": 0.0, "pano": None, "pano_last": None}
                with self.beh_lock:
                    self.beh = beh
                self.tp = tp
                pose = self._pose_now()
                self.event("behavior_start", name="teleop", session=tp["id"], speed=speed, vcap=vcap)
                self.clog_line("teleop", "start", session=tp["id"], owner=owner[:8], speed=speed, vcap=vcap,
                               max_speed=self.max_speed, pose=None if pose is None else
                               f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f}",
                               **{k: cfg[k] for k in ("deadman_ms", "release_stop", "vel_ms", "tick_ms", "back_mm",
                                                       "dead_zone", "drive_cone_deg", "back_cone_deg", "pivot_max_mm_s",
                                                       "wheel_slew_mm_s2", "idle_end_s")})
                self._nav(nav_state="navigating", target=None)   # the mission contract has no teleop state
                tp["thread"] = threading.Thread(target=self._tp_run, args=(tp,), daemon=True, name="teleop")
                tp["thread"].start()
            except BaseException:
                with self.beh_lock:
                    self.beh = None
                self.motion_lock.release()
                raise
        return self._tp_state(owner)

    def _tp_session(self, owner):
        tp = self.tp
        if tp is None or tp["end"] is not None:
            why = tp["result"]["why"] if tp is not None and tp["result"] else None
            raise ToolError("not_active", "no joystick session is running" + (f" (the last one ended: {why})"
                                                                               if why else "") + ": Start on the page")
        if owner is not None and tp["owner"] != owner:
            raise ToolError("teleop_active", f"another joystick page is driving (session {tp['id']})")
        return tp

    def op_teleop_stick(self, owner, x, y, seq, speed=None, why=None, rtt_ms=None):
        """One stick update from the page that owns the session: x right, y up, -1 to 1; seq rises with every update
        (older ones are ignored). A centred stick stops the car at once (why labels that stop: page_hidden when the
        page went away). speed: change the speed choice. rtt_ms: the page's last round trip (mapping's wifi.jsonl).
        A stick off centre during a panorama cancels it at once (STOP first). Returns the teleop state."""
        owner = self._owner(owner)
        x, y = self._stick_num(x, "x"), self._stick_num(y, "y")
        seq = self._whole(seq, "seq")
        if rtt_ms is not None and not isinstance(rtt_ms, bool) and isinstance(rtt_ms, (int, float)) \
                and 0 <= rtt_ms < 60000:
            self.page_rtt = (round(rtt_ms), self.clock.ms())
        tp = self._tp_session(owner)
        off = teleop.sector(x, y, tp["cfg"])[0] != "centre"
        if off and tp["pano"] is not None and seq > tp["stick"]["seq"]:
            with self.beh_lock:                 # before the lock: the teleop thread may be writing a frame
                self.br.send("STOP")
        with tp["lock"]:
            if seq <= tp["stick"]["seq"]:
                tp["stale"] += 1
                return self._tp_state(owner)
            if off and tp["pano"] is not None:
                tp["stick"] = {"x": x, "y": y, "seq": seq, "t": time.monotonic()}
                tp["updates"] += 1
                self._pano_end(tp, "stick", stopped=True)
                return self._tp_state(owner)
            if speed is not None and speed != tp["speed"]:
                tp["vcap"] = teleop.speed_of(speed, self.max_speed)
                tp["speed"] = speed
                tp["ctl"].set_speed(tp["vcap"])
                self.clog_line("teleop", "speed", speed=speed, vcap=tp["vcap"])
            tp["stick"] = {"x": x, "y": y, "seq": seq, "t": time.monotonic()}
            tp["updates"] += 1
            if teleop.sector(x, y, tp["cfg"])[0] == "centre":
                if tp["ctl"].moving or tp["back_cmd"] is not None:
                    self._tp_stop(tp, str(why)[:20] if why in ("page_hidden",) else "release")
                if not tp["armed"]:
                    tp["armed"] = True
                    self.clog_line("teleop", "arm", seq=seq)
        return self._tp_state(owner)

    def op_teleop_end(self, owner=None, why="page"):
        """End the joystick session: the car stops (STOP) and other ops may move it again. owner: the page's id
        (another page's session is not ended; the stop op ends any)."""
        tp = self._tp_session(None if owner is None else self._owner(owner))
        self.clog_line("teleop", "end_request", why=str(why).replace(" ", "_")[:40])
        self._tp_request_end(tp, "end")
        return {"ended": True, **(tp["result"] or {})}

    def op_teleop_state(self, owner=None):
        """The teleop state for the page while it is not driving (link, ToF, Tier 0, who drives). Sends nothing."""
        return self._tp_state(owner)

    def _tp_request_end(self, tp, why):
        with tp["lock"]:
            if tp["end"] is None:
                tp["end"] = why
        th = tp.get("thread")
        if th is not None and th is not threading.current_thread():
            th.join(timeout=3.0)

    def _tp_stop(self, tp, why, **kw):
        """Stop the car for this reason (tp lock held). Tier 0, STALL and TIMEOUT were stopped by the serial reader."""
        cfg, ctl = tp["cfg"], tp["ctl"]
        v = round(max(abs(ctl.vl), abs(ctl.vr)))
        mode = "back" if tp["back_cmd"] is not None else ctl.mode
        body = None
        if why not in ("tier0", "stall", "esp32_timeout"):
            body = "BRAKE" if cfg["release_stop"] == "brake" and why in ("release", "deadman", "page_hidden",
                                                                          "before_back", "back_cancel") else "STOP"
            with self.beh_lock:
                self.br.send(body)
        backing = tp["back_cmd"] is not None
        ctl.stopped()
        tp["back_cmd"] = None
        if tp["pano"] is not None:
            self._pano_end(tp, why, stopped=True)
        self._cmd_v = (0, 0)
        self.motion_end_t = self.clock.ms()
        tp["stops"][why] += 1
        tp["last_stop"] = {"why": why, "t": time.monotonic()}
        tp["st_until"] = time.monotonic() + TELEOP_STOP_WATCH_MS / 1000
        if why not in ("release", "before_back") and tp["armed"]:
            tp["armed"] = False
        pose = self._pose_now()
        self.event("teleop_stop", why=why, session=tp["id"], v=v, cmd=body or "reader", backing=int(backing), **kw)
        self.clog_line("teleop", "stop", why=why, v=v, mode=mode, cmd=body or "reader", backing=int(backing),
                       armed=int(tp["armed"]), pose=None if pose is None else f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f}",
                       **kw)

    def _tp_send_vel(self, tp, vl, vr):
        if vl + vr < 0:                         # never a net-backward VEL: the backward cap is per command
            raise RuntimeError(f"teleop refused a backward VEL {vl} {vr}")
        c = self._beh_send(tp["beh"], f"VEL {vl} {vr} {int(tp['cfg']['vel_ms'])}")
        if c is not None:
            tp["seqq"].append(c.seq)
            if len(tp["beh"]["seqs"]) > 2 * TELEOP_SEQS_KEEP:
                with self.beh_lock:
                    tp["beh"]["seqs"] = set(tp["seqq"]) | ({tp["back_cmd"].seq} if tp["back_cmd"] else set())
            self._cmd_v = (vl, vr)
            tp["max_v"] = max(tp["max_v"], abs(vl), abs(vr))
        return c

    def _tp_heading(self, tp):
        st = self.br.last_st if self.br else None
        if st is None or self.clock.ms() - st[0] > TELEOP_HEADING_MS:
            return None
        m = st[1]
        h = m.get("hg") if m.get("hs") == "gyro" and m.get("hg") is not None else m.get("h")
        return None if h is None else float(h)

    def _tp_run(self, tp):
        """The teleop loop, its own thread. Ends in STOP whatever ends it."""
        br, cfg, ctl, beh = self.br, tp["cfg"], tp["ctl"], tp["beh"]
        period = cfg["tick_ms"] / 1000
        why = None
        last_t = time.monotonic()
        last_vel = last_st = 0.0
        sent = (0, 0)
        nxt = time.monotonic()
        try:
            while why is None:
                nxt += period
                self.stop.wait(max(0.0, nxt - time.monotonic()))
                if time.monotonic() - nxt > 1.0:
                    nxt = time.monotonic()
                now = time.monotonic()
                dt, last_t = now - last_t, now
                with tp["lock"]:
                    b = self._beh_why(beh)
                    if tp["end"] is not None:
                        why = tp["end"]
                        break
                    if b in ("shutdown", "latched", "stopped"):
                        why = b
                        break
                    if b is not None:           # tier0, stall, esp32_timeout: the reader sent STOP
                        with self.beh_lock:
                            beh["abort"] = None
                        e = self.last_tier0 if b == "tier0" else None
                        if b == "tier0":
                            tp["tier0"] += 1
                            tp["last_tier0"] = dict(e or {}, t=now)
                        self._tp_stop(tp, b, **({"min": e.get("min"), "center": e.get("center"), "t0": e.get("t0")}
                                                if e else {}))
                        sent = (0, 0)
                        continue
                    bc = tp["back_cmd"]
                    if bc is not None and bc.evt is not None:
                        self.clog_line("teleop", "evt", cmd="back", seq=bc.seq, kind=bc.evt["kind"],
                                       dist=bc.evt.get("dist"))
                        tp["back_cmd"] = None
                        ctl.stopped()
                        ctl.mode = "back_hold"
                        sent = (0, 0)
                    stick = tp["stick"]
                    age_ms = (now - stick["t"]) * 1000
                    tp["ticks"] += 1
                    pushed = tp["armed"] and teleop.sector(stick["x"], stick["y"], cfg)[0] != "centre"
                    if tp["pano"] is not None:
                        if age_ms > tp["pano"]["cfg"]["link_lost_ms"]:
                            self._pano_end(tp, "link_lost", since_ms=round(age_ms))
                        else:
                            self._pano_step(tp, now)
                        sent = (0, 0)
                        continue
                    if now - last_st >= TELEOP_STATUS_MS / 1000 and (ctl.moving or tp["back_cmd"] is not None
                                                                    or pushed or now < tp["st_until"]):
                        br.send("STATUS")
                        last_st = now
                    if age_ms > cfg["idle_end_s"] * 1000:
                        why = "idle"
                        break
                    if age_ms > cfg["deadman_ms"]:
                        if ctl.moving or tp["back_cmd"] is not None:
                            self._tp_stop(tp, "deadman", since_ms=round(age_ms))
                            sent = (0, 0)
                        elif tp["armed"]:
                            tp["armed"] = False
                            self.clog_line("teleop", "disarm", why="deadman", since_ms=round(age_ms))
                        continue
                    if not tp["armed"]:
                        if tp["ticks"] % cfg["log_idle_every"] == 0:
                            self._tp_tick_log(tp, stick, age_ms, None)
                        continue
                    if tp["hshift"] and ctl.hold is not None:
                        ctl.hold += tp["hshift"]
                    tp["hshift"] = 0.0
                    if tp["back_cmd"] is not None:
                        sec = teleop.sector(stick["x"], stick["y"], cfg)[0]
                        if sec not in ("back", "back_short"):
                            self._tp_stop(tp, "back_cancel")
                            sent = (0, 0)
                        continue
                    h = self._tp_heading(tp)
                    dec = ctl.step(dt, stick["x"], stick["y"], h)
                    if dec.kind == "vel":
                        if (dec.vl, dec.vr) == (0, 0):
                            if sent != (0, 0):
                                self._tp_stop(tp, "release")
                                sent = (0, 0)
                        elif (now - last_vel >= TELEOP_VEL_REPEAT_MS / 1000
                              or max(abs(dec.vl - sent[0]), abs(dec.vr - sent[1])) >= TELEOP_VEL_CHANGE_MM_S):
                            if self._tp_send_vel(tp, dec.vl, dec.vr) is not None:
                                sent, last_vel = (dec.vl, dec.vr), now
                    elif dec.kind == "stop":
                        self._tp_stop(tp, dec.why)
                        sent = (0, 0)
                    elif dec.kind == "back":
                        c = self._beh_send(beh, f"DRIVE {-dec.mm} {dec.preset}")
                        if c is not None:
                            tp["back_cmd"], tp["back_mm"] = c, dec.mm
                            tp["backs"] += 1
                            self.clog_line("teleop", "back", mm=dec.mm, preset=dec.preset, seq=c.seq)
                    self._tp_tick_log(tp, stick, age_ms, dec, h)
        except BridgeError as e:
            why = "link_error"
            self.clog_line("teleop", "error", detail=str(e)[:100])
        except Exception as e:                  # noqa: BLE001 - a bug must still end in STOP
            why = "internal_error"
            self.clog_line("teleop", "error", detail=f"{type(e).__name__}:{e}"[:150])
        finally:
            self._tp_finish(tp, why or "internal_error")

    def _tp_tick_log(self, tp, stick, age_ms, dec, h=None):
        ctl = tp["ctl"]
        moving = ctl.moving or tp["back_cmd"] is not None
        if not moving and dec is not None and dec.kind == "idle" and tp["ticks"] % tp["cfg"]["log_idle_every"]:
            return
        pose = self._pose_now()
        tof = self._tof()
        self.clog_line("teleop", "tick", mode=ctl.mode if tp["back_cmd"] is None else "back", armed=int(tp["armed"]),
                       vl=round(ctl.vl), vr=round(ctl.vr), h=None if h is None else f"{h:.1f}",
                       pose=None if pose is None else f"{pose[0]:.0f},{pose[1]:.0f},{pose[2]:.1f}",
                       tof=None if tof is None else f"{tof['l']},{tof['c']},{tof['r']}", seq=stick["seq"],
                       age=round(age_ms), **(dec.log if dec is not None else {"sx": f"{stick['x']:+.2f}",
                                                                              "sy": f"{stick['y']:+.2f}"}))

    def _tp_finish(self, tp, why):
        """End the session: STOP (always), the motion lock released, the result kept for the page."""
        stopped_by = tp["beh"]["cancel"]
        with tp["lock"]:
            tp["end"] = tp["end"] or why
            try:
                if self.br is not None and not self.br.error:
                    with self.beh_lock:
                        self.br.send("STOP")
            except BridgeError:
                pass
            v = round(max(abs(tp["ctl"].vl), abs(tp["ctl"].vr)))
            tp["ctl"].stopped()
            tp["back_cmd"] = None
            if tp["pano"] is not None:
                self._pano_end(tp, why, stopped=True)
            tp["stops"][why] += 1
            tp["last_stop"] = {"why": why, "t": time.monotonic()}
            elapsed = self.clock.ms() - tp["t0"]
            stops = ",".join(f"{k}:{n}" for k, n in sorted(tp["stops"].items()))
            tp["result"] = {"why": why, "session": tp["id"], "elapsed_ms": elapsed, "stops": dict(tp["stops"]),
                            "tier0": tp["tier0"], "backs": tp["backs"], "max_v": tp["max_v"],
                            **({"stopped_by": stopped_by} if why == "stopped" else {})}
            self.event("teleop_stop", why=why, session=tp["id"], v=v, cmd="STOP", end=1,
                       **({"stopped_by": stopped_by} if why == "stopped" else {}))
            self.clog_line("teleop", "stop", why=why, v=v, cmd="STOP", end=1)
            self.clog_line("teleop", "end", why=why, session=tp["id"], stopped_by=stopped_by if why == "stopped" else None,
                           elapsed_ms=elapsed, stops=stops, tier0=tp["tier0"], backs=tp["backs"], max_v=tp["max_v"],
                           updates=tp["updates"], stale=tp["stale"], ticks=tp["ticks"])
            self.event("behavior_end", name="teleop", result=why, session=tp["id"])
            with self.beh_lock:
                if self.beh is tp["beh"]:
                    self.beh = None
            self._cmd_v = (0, 0)
            self.motion_end_t = self.clock.ms()
        self.motion_lock.release()
        self._nav(nav_state="idle", last_action={"tool": "teleop", "args": {}, "result": why})

    def _tp_state(self, owner=None):
        """What the joystick page shows: the session (or how the last one ended), the stick link, the ToF with Tier 0's
        threshold now, Tier 0 events, the ESP32 link."""
        tp = self.tp
        now = time.monotonic()
        st = self.br.last_st if self.br else None
        t0_now = st[1].get("t0") if st and self.clock.ms() - st[0] < 3000 else None
        out = {"active": tp is not None and tp["end"] is None, "max_speed": self.max_speed,
               "speeds": {k: teleop.speed_of(k, self.max_speed) for k in teleop.SPEEDS}, "tof": self._tof(),
               "t0_mm": t0_now, "latched": self.latched, "esp32_mode": st[1].get("mode") if st else None,
               "serial_ok": bool(self.br and not self.br.error), "camera": self.vision is not None,
               "behavior": self.beh and self.beh["name"], "server_t": self.clock.ms(),
               "mapping": self._map_brief()}
        if tp is None:
            return out
        mine = owner is not None and owner == tp["owner"]
        out.update(session=tp["id"], mine=mine)
        last = tp["last_stop"]
        out["last_stop"] = None if last is None else {"why": last["why"], "ago_ms": round((now - last["t"]) * 1000)}
        lt = tp["last_tier0"]
        out["tier0"] = {"n": tp["tier0"], "last": None if lt is None else {
            "ago_ms": round((now - lt["t"]) * 1000), "min": lt.get("min"), "center": lt.get("center"),
            "t0": lt.get("t0"), "why": lt.get("why")}}
        out["pano_last"] = tp["pano_last"]
        out["pano"] = self._pano_brief(tp)
        if tp["end"] is not None:
            out["ended"] = tp["result"] or {"why": tp["end"]}
            return out
        ctl, cfg = tp["ctl"], tp["cfg"]
        out.update(speed=tp["speed"], vcap=tp["vcap"], mode=ctl.mode if tp["back_cmd"] is None else "back",
                   armed=tp["armed"], vl=round(ctl.vl), vr=round(ctl.vr), backs=tp["backs"],
                   stick_age_ms=round((now - tp["stick"]["t"]) * 1000), deadman_ms=cfg["deadman_ms"],
                   back_mm=cfg["back_mm"], seq=tp["stick"]["seq"], stops=dict(tp["stops"]),
                   elapsed_s=self._tp_age_s(tp))
        return out

    # ---------------- camera_frame (the joystick page's camera view) ----------------
    def op_camera_frame(self, width=480, quality=60):
        """The newest camera frame as a JPEG, base64, scaled to width (FRAME_W_MIN to FRAME_W_MAX). Encoded at most
        once per frame and size, however many pages ask. Needs --camera. Nothing is saved."""
        width = self._whole(width, "width")
        quality = self._whole(quality, "quality")
        if not FRAME_W_MIN <= width <= FRAME_W_MAX or not FRAME_Q_MIN <= quality <= FRAME_Q_MAX:
            raise ValueError(f"width {FRAME_W_MIN} to {FRAME_W_MAX}, quality {FRAME_Q_MIN} to {FRAME_Q_MAX}")
        if self.vision is None:
            raise ToolError("not_available", "the camera is off (robotd without --camera)")
        snap = self.vision.snapshot()
        if snap is None:
            raise ToolError("not_available", "no camera frame yet")
        t, img = snap
        with self.frame_lock:
            fc = self.frame_cache
            if fc is not None and fc[:3] == (t, width, quality):
                return dict(fc[3], age_ms=self.clock.ms() - t, **self._cam_stall())
            import cv2
            h = max(1, round(img.shape[0] * width / img.shape[1]))
            small = img if width == img.shape[1] else cv2.resize(img, (width, h), interpolation=cv2.INTER_AREA)
            q = quality
            while True:
                ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, q])
                if not ok:
                    raise ToolError("internal_error", "JPEG encoding failed")
                b64 = base64.b64encode(jpg.tobytes()).decode()
                if len(b64) <= FRAME_B64_MAX or q <= FRAME_Q_MIN:
                    break
                q -= 10
            rep = {"t_pi": t, "width": width, "height": h, "quality": q, "bytes": len(jpg), "jpeg_b64": b64}
            self.frame_cache = (t, width, quality, rep)
        return dict(rep, age_ms=self.clock.ms() - t, **self._cam_stall())

    def _cam_stall(self):
        """{stalled, reopens} of the camera (_camera_watch), for camera_frame."""
        src = getattr(self.vision, "source", None)
        if src is None or not hasattr(src, "stall"):
            return {"stalled": False, "reopens": 0}
        st = src.stall()
        return {"stalled": bool(st["stalled"]), "reopens": st["reopens"]}

    # ---------------- panorama (semantic stage 4): six still frames at fixed headings, inside the teleop session -------
    def _pano_brief(self, tp):
        p = tp["pano"]
        if p is None:
            return None
        return {"id": p["id"], "k": len(p["frames"]), "n": len(p["targets"]) if p["targets"] else
                round(360 / p["cfg"]["pano_step_deg"]), "phase": p["phase"], "frame": p["frame"],
                "target": p["targets"][p["k"]] if p["targets"] else None}

    def op_teleop_panorama(self, owner):
        """Panorama here (the joystick page): the car stops, then pivots to six headings (home frame when the heading is
        anchored, from the start heading otherwise) and takes a settled frame at each. Belongs to the teleop session;
        needs a mapping session and the camera. Any stick input, STOP, Tier 0 or a lost link cancels it; the place is
        kept only with all six frames. Returns the teleop state at once (the page polls it)."""
        owner = self._owner(owner)
        tp = self._tp_session(owner)
        rec = self.mapping
        if rec is None:
            raise ToolError("not_mapping", "no mapping session: tap Start mapping first")
        if self.vision is None:
            raise ToolError("not_available", "the camera is off (robotd without --camera)")
        try:
            cfg = mapping.load()
        except ValueError as e:
            raise ToolError("bad_config", str(e)) from None
        with tp["lock"]:
            if tp["pano"] is not None:
                return self._tp_state(owner)
            if tp["back_cmd"] is not None:
                raise ToolError("busy", "a back-up is running: let it finish, then Panorama here")
            tof = self._tof()
            if tof is None or tof["age_ms"] > TOF_FRESH_MS:
                raise ToolError("not_safe_to_move", "no fresh ToF frame")
            near = min(tof["l"], tof["c"], tof["r"])
            if near < turn_clear_mm():
                raise ToolError("not_safe_to_move", f"ToF reads {near} mm ahead, a pivot needs at least "
                                f"{turn_clear_mm()}: back up or move to a clearer spot")
            if tp["ctl"].moving:
                self._tp_stop(tp, "panorama")
            pid, partial = rec.new_place_dir()
            held = not self.posefilter.holding
            if held:                            # a POSE SET resets hg: none mid-pivot (as scan_360)
                self.posefilter.hold()
            tp["armed"] = False
            tp["pano"] = {"id": pid, "dir": partial, "cfg": cfg, "phase": "still", "t_req": self.clock.ms(),
                          "t_phase": time.monotonic(), "last_st": 0.0, "targets": None, "k": 0, "retries": 0,
                          "frames": [], "cmd": None, "held": held, "frame": None, "t0_mono": time.monotonic()}
            self.event("panorama", id=pid, session=rec.id, phase="start")
            self.clog_line("panorama", "start", id=pid, session=rec.id, tof=f"{tof['l']},{tof['c']},{tof['r']}")
            return self._tp_state(owner)

    def _pano_st(self, p, now, since_ms):
        """The newest ST if it arrived after since_ms (Pi ms), else None; asks for STATUS at most every PANO_STATUS_MS."""
        st = self.br.last_st
        if st is not None and st[0] > since_ms:
            return st
        if now - p["last_st"] >= PANO_STATUS_MS / 1000:
            self.br.send("STATUS")
            p["last_st"] = now
        return None

    @staticmethod
    def _st_heading(m):
        h = m.get("hg") if m.get("hs") == "gyro" and m.get("hg") is not None else m.get("h")
        return None if h is None else float(h)

    def _pano_step(self, tp, now):
        """One teleop tick of the panorama (tp lock held)."""
        p, cfg = tp["pano"], tp["pano"]["cfg"]
        waited = (now - p["t_phase"]) * 1000
        if p["phase"] == "still":
            st = self._pano_st(p, now, max(p["t_req"], self.motion_end_t))
            m = st and st[1]
            if m is None or m.get("cmd", 0) != 0 or m.get("vl", 0) != 0 or m.get("vr", 0) != 0:
                if waited > cfg["frame_wait_ms"] + 1500:
                    self._pano_end(tp, "not_still")
                return
            h = self._st_heading(m)
            anchored = self.pose_src != "none"
            p["frame"] = "home" if anchored else "relative"
            p["base"] = 0.0 if anchored else h
            p["targets"] = mapping.pano_plan(h, cfg["pano_step_deg"], p["base"])
            p["h"] = h
            p["start"] = (float(m.get("x", 0)), float(m.get("y", 0)), h)
            p["t_start"] = st[0]
            ms, mm = (None, None) if self.mapping is None else self.mapping.since_home_fix(st[0])
            p["quality"] = {"anchored": anchored, "pose_src": self.pose_src, "heading_src": "gyro" if m.get("hs") == "gyro" else "encoder",
                            "home_fix_ms": ms, "home_fix_mm": mm}
            self.clog_line("panorama", "plan", id=p["id"], frame=p["frame"], h=f"{h:.1f}",
                           targets=",".join(f"{t:.0f}" for t in p["targets"]))
            p["phase"], p["t_phase"] = "turn", now
            return self._pano_step(tp, now)
        if p["phase"] == "turn":
            target = p["targets"][p["k"]]
            d = int(round(mapping.wrap(target - p["h"])))
            if d == 0:
                p["phase"], p["t_phase"], p["moved_t"] = "settle", now, self.clock.ms()
                return
            self._cmd_v = (0, 0)
            c = self._beh_send(tp["beh"], f"TURN {d} {cfg['pivot_preset']}")
            if c is None:
                return                          # aborted: the loop's abort branch ends the panorama
            p.update(cmd=c, deg=d, phase="turning", t_phase=now)
            self.clog_line("panorama", "turn", id=p["id"], k=p["k"], target=f"{target:.0f}", deg=d, seq=c.seq,
                           retry=p["retries"])
            return
        if p["phase"] == "turning":
            c = p["cmd"]
            if c.reply is not None and not c.acked:
                self._pano_end(tp, "rejected", reason=c.reply.get("reason"))
                return
            if c.evt is None:
                if waited > (abs(p["deg"]) / 20 + PANO_TURN_SLACK_S) * 1000:
                    self._pano_end(tp, "no_evt")
                return
            e = c.evt
            self.clog_line("panorama", "evt", id=p["id"], k=p["k"], kind=e["kind"], deg=e.get("deg"), hs=e.get("hs"))
            if e["kind"] != "DONE":             # TIER0 / STALL / TIMEOUT also abort through the reader
                self._pano_end(tp, e["kind"].lower(), stopped=True)
                return
            self.motion_end_t = self.clock.ms()
            p["phase"], p["t_phase"], p["moved_t"] = "settle", now, self.motion_end_t
            return
        if p["phase"] == "settle":
            if waited < cfg["settle_ms"]:
                return
            want = p["moved_t"] + max(cfg["settle_ms"], CAPTURE_SETTLE_MS)
            st = self._pano_st(p, now, want)
            snap = self.vision.snapshot() if self.vision else None
            if st is None or snap is None or snap[0] < want:
                if waited > cfg["settle_ms"] + cfg["frame_wait_ms"]:
                    self._pano_end(tp, "no_frame" if st is not None else "no_status")
                return
            m = st[1]
            h = self._st_heading(m)
            target = p["targets"][p["k"]]
            err = mapping.wrap(h - target)
            p["h"] = h
            if abs(err) > cfg["retry_deg"] and p["retries"] < cfg["max_retries"] and round(err) != 0:
                p["retries"] += 1
                p["phase"], p["t_phase"] = "turn", now
                return
            k = p["k"]
            t, img = snap
            path = p["dir"] / f"h{k}.jpg"
            self.mapping.write_image(path, img, cfg["thumb_width"])
            tof = self._tof()
            pose = [round(float(m.get("x", 0))), round(float(m.get("y", 0))), round(h, 1)]
            p["frames"].append({"k": k, "file": str(path), "target_deg": round(target, 1), "heading_deg": round(h, 1),
                                "err_deg": round(err, 1), "pose": pose, "t": t, "st_t": st[0],
                                "retries": p["retries"],
                                "tags": [{"id": v["id"], "dist_mm": v["dist_mm"], "bearing_deg": v["bearing_deg"]}
                                         for v in self._visible_tags()],
                                "tof": None if tof is None else {"l": tof["l"], "c": tof["c"], "r": tof["r"]}})
            self.clog_line("panorama", "frame", id=p["id"], k=k, target=f"{target:.0f}", h=f"{h:.1f}",
                           err=f"{err:+.1f}", retries=p["retries"], frame_t=t, pose=",".join(map(str, pose)))
            p["k"], p["retries"] = k + 1, 0
            if p["k"] >= len(p["targets"]):
                self._pano_end(tp, "done")
            else:
                p["phase"], p["t_phase"] = "turn", now

    def _pano_end(self, tp, why, stopped=False, **kw):
        """End the panorama (tp lock held): kept with all frames (why done), else the partial folder removed and the
        car stopped (STOP unless stopped already). The pose filter's hold is released either way."""
        p, rec = tp["pano"], self.mapping
        tp["pano"] = None
        kept = why == "done" and len(p["frames"]) == len(p["targets"] or ())
        if not kept and not stopped and self.br is not None and not self.br.error:
            with self.beh_lock:
                self.br.send("STOP")
        self.motion_end_t = self.clock.ms()
        place = None
        if rec is not None:
            if kept:
                fs = p["frames"]
                place = {"id": p["id"], "session": rec.id, "t": p["t_start"], "t_end": self.clock.ms(),
                         "time": housegraph.now_iso(), "pose": [round(p["start"][0]), round(p["start"][1]),
                                                                round(p["start"][2], 1)],
                         "frame": p["frame"], "heading_base": round(p["base"], 1), "quality": p["quality"],
                         "frames": fs, "tags_seen": sorted({g["id"] for f in fs for g in f["tags"]}),
                         "tof": [{"heading_deg": f["heading_deg"], **(f["tof"] or {})} for f in fs],
                         "max_err_deg": max(abs(f["err_deg"]) for f in fs),
                         "elapsed_ms": round((time.monotonic() - p["t0_mono"]) * 1000)}
                rec.keep_place(p["id"], p["dir"], place)
            else:
                rec.drop_place(p["dir"], why)
        tp["pano_last"] = {"id": p["id"] if kept else None, "result": why, "kept": kept, "frames": len(p["frames"]),
                           "frame": p["frame"], "max_err_deg": place and place["max_err_deg"],
                           "thumbs": [f"panoramas/{p['id']}/t{f['k']}.jpg" for f in p["frames"]] if kept else [],
                           "t": self.clock.ms()}
        self.event("panorama", id=p["id"], phase="end", result=why, kept=int(kept), frames=len(p["frames"]), **kw)
        self.clog_line("panorama", "end", id=p["id"], why=why, kept=int(kept), frames=len(p["frames"]),
                       elapsed_ms=round((time.monotonic() - p["t0_mono"]) * 1000), **kw)
        if p["held"] and self.posefilter.holding and not self.find_hold:
            self._release_hold()

    # ---------------- mapping session (semantic stage 4): the recorder, then the house graph at Finish ----------------
    def _map_brief(self):
        rec = self.mapping
        if rec is None:
            return {"active": False, "last": self.map_last, "graph": self._graph_brief()}
        now = self.clock.ms()
        return {"active": True, "kind": rec.info.get("kind", "map"), "base": rec.info.get("base"),
                "graph": self._graph_brief(), "id": rec.id, "dir": str(rec.dir),
                "elapsed_s": round((now - rec.info["t_start"]) / 1000),
                "places": len(rec.places), "trail_mm": round(rec.trail_mm), "pose_rows": rec.counts["pose"],
                "sightings": rec.counts["sightings"], "frames": rec.counts["frames"],
                "heading": "anchored" if self.pose_src != "none" else "unknown", "pose_src": self.pose_src,
                "wifi_dbm": getattr(rec, "last_dbm", None), "cancelled": rec.counts["panoramas_cancelled"]}

    def _graph_brief(self):
        """The state folder's house graph in a line: {session, version, places, anchor_sessions}, or None. Read again
        only when the file changes."""
        if self.state_dir is None:
            return None
        f = self.state_dir / housegraph.FILE
        try:
            mt = f.stat().st_mtime_ns
        except OSError:
            return None
        if self.graph_cache is None or self.graph_cache[0] != mt:
            try:
                g = housegraph.Store(self.state_dir).load()
            except Exception:                   # noqa: BLE001 - a bad file shows as no graph, never stops the page
                g = None
            self.graph_cache = (mt, None if g is None else {
                "session": g.get("session"), "version": g.get("version"), "places": len(g.get("places", [])),
                "anchor_sessions": g.get("anchor_sessions", []), "corrected": bool(g.get("correction"))})
        return self.graph_cache[1]

    def op_mapping_state(self):
        """The mapping session's state (the page's mapping row), or the last session's Finish report."""
        return self._map_brief()

    def op_mapping_start(self, kind="map"):
        """Start the recorder (Start mapping on the page): a session folder in the maps folder, the trail, every tag
        sighting, driving frames, the Wi-Fi signal and panoramas until mapping_finish. Moves nothing. Starting while
        one runs returns its state. kind (docs/house-graph.md): map, a full mapping drive (its places can replace the
        house graph's, after a confirm at Finish); anchors, extra tag passes added to the house graph's session's
        drift correction (never its places); check, a validation drive (recorded and reported, changes nothing)."""
        if kind not in mapping.KINDS:
            raise ValueError(f"kind must be one of {', '.join(mapping.KINDS)}")
        with self.map_lock:
            if self.mapping is not None:
                return self._map_brief()
            g = self._graph_brief()
            if kind == "anchors" and not (g and g["places"]):
                raise ToolError("not_available", "no house graph with places to add anchor passes to: do a full "
                                "mapping drive first (kind map)")
            try:
                cfg = mapping.load()
            except ValueError as e:
                raise ToolError("bad_config", str(e)) from None
            if self.maps_dir is None:
                raise ToolError("not_available", "robotd has no maps folder")
            rec = mapping.Recorder(self.maps_dir, cfg, self.run_id, self.run_dir, t_start=self.clock.ms())
            if self.home_fix_t is not None:     # anchored on the home tag before Start: the drift counts from there
                rec.home_fix = (self.home_fix_t, 0.0)
            rec.info["home_tag"] = self.printed[0]
            rec.info["kind"] = kind
            if kind != "map":
                rec.info["base"] = g["session"] if g else None
            rec.save_info()
            rec.stop = threading.Event()
            self.mapping = rec
            self.map_last = None
            self.map_thread = threading.Thread(target=self._map_run, args=(rec,), daemon=True, name="mapping")
            self.map_thread.start()
            self.event("mapping_start", session=rec.id, kind=kind, dir=rec.dir)
            return self._map_brief()

    def _map_run(self, rec):
        """The recorder thread: a pose row per new ST (asking STATUS when the newest is older than a period), driving
        frames and Wi-Fi rows at their rates."""
        cfg = rec.cfg
        period = 1 / cfg["trail_hz"]
        last_ms = None
        next_frame = next_wifi = time.monotonic()
        last_frame_t = -1
        nxt = time.monotonic()
        while not rec.stop.is_set() and not self.stop.is_set():
            nxt += period
            rec.stop.wait(max(0.0, nxt - time.monotonic()))
            if time.monotonic() - nxt > 1.0:
                nxt = time.monotonic()
            try:
                br = self.br
                if br is None or br.error:
                    continue
                st = br.last_st
                if st is None or self.clock.ms() - st[0] > period * 500:   # its reply is the next tick's row
                    br.send("STATUS")
                if st is not None and st[1].get("ms") != last_ms and "x" in st[1]:
                    m = st[1]
                    last_ms = m.get("ms")
                    rec.pose(st[0], float(m["x"]), float(m.get("y", 0)), float(m["h"]),
                             "gyro" if m.get("hs") == "gyro" else "encoder", self.pose_src, m.get("vl"), m.get("vr"))
                now = time.monotonic()
                if cfg["frame_hz"] and now >= next_frame and self.vision is not None:
                    next_frame = now + 1 / cfg["frame_hz"]
                    snap = self.vision.snapshot()
                    if snap is not None and snap[0] != last_frame_t:
                        last_frame_t = snap[0]
                        moving = bool(st and (st[1].get("vl") or st[1].get("vr")))
                        rec.frame(snap[0], snap[1], self.pose_at(snap[0]) or self._pose_now(), moving)
                if cfg["wifi_hz"] and now >= next_wifi:
                    next_wifi = now + 1 / cfg["wifi_hz"]
                    w = mapping.read_wifi(self.wifi_path)
                    rec.last_dbm = w and w["dbm"]
                    rtt = self.page_rtt
                    tp = self.tp
                    age = (round((now - tp["stick"]["t"]) * 1000) if tp is not None and tp["end"] is None else None)
                    rec.wifi(self.clock.ms(), w, self._pose_now(),
                             rtt[0] if rtt and self.clock.ms() - rtt[1] <= MAP_RTT_MS else None, age)
            except (BridgeError, OSError) as e:
                self.event("mapping_error", detail=str(e).replace(" ", "_")[:120])
            except Exception as e:              # noqa: BLE001 - the recorder must not die mid-drive
                self.event("mapping_error", detail=f"{type(e).__name__}:{e}".replace(" ", "_")[:150])

    def op_mapping_finish(self, write_tags=None, replace_places=None):
        """Finish mapping: the recorder stops (a panorama running is cancelled), then by the session's kind
        (docs/house-graph.md):
          map      the house graph is built from the session: places, trail edges, the anchors' estimates, the loop
                   closure, the map image. When the state folder's graph already holds another session's places they
                   are replaced only with replace_places true (the page asks first); otherwise the session is kept on
                   disk and the graph is left as it is (graph_written false). Anchors within s4_mapping are written
                   with tag_set as write_tags allows (default unset: only anchors with no position yet), and only when
                   the graph is written.
          anchors  the drift correction of the graph's session with every anchor pass recorded against it, this one
                   included (robot/mapcorrect.py): corrected place poses and anchors into the graph (version + 1, the
                   places themselves kept), each anchor within s5_validation written (write_tags default all).
          check    a report only (loop closure, repeat passes, the anchors seen): nothing written.
        Returns the report."""
        if write_tags not in (None, "unset", "all", "none"):
            raise ValueError("write_tags must be unset, all or none")
        with self.map_lock:
            rec = self.mapping
            if rec is None:
                raise ToolError("not_mapping", "no mapping session is running")
            tp = self.tp
            if tp is not None and tp["pano"] is not None:
                with tp["lock"]:
                    if tp["pano"] is not None:
                        self._pano_end(tp, "finish")
            rec.stop.set()
            if self.map_thread is not None:
                self.map_thread.join(timeout=3)
            self.mapping = None
            t_end = self.clock.ms()
            rec.close(t_end)
            kind = rec.info.get("kind", "map")
            if kind == "anchors":
                report = self.map_correct_anchors(rec, write_tags or "all")
            elif kind == "check":
                report = self.map_check(rec.dir)
            else:
                g = self._graph_brief()
                other = bool(g and g["places"] and g["session"] != rec.id)
                if other and replace_places is not True:
                    report = self.map_build(rec.dir, "none", state=False)
                    report["graph_written"] = False
                    report["graph_why"] = (f"the house graph holds session {g['session']}'s {g['places']} places: "
                                           "kept (Finish with replace_places to replace them)")
                else:
                    report = self.map_build(rec.dir, write_tags or "unset")
                    report["graph_written"] = True
            report["kind"] = kind
            rec.close_info = report
            rec.info["report"] = report
            rec.save_info()
            self.map_last = {"id": rec.id, "dir": str(rec.dir), **{k: report.get(k) for k in (
                "kind", "places", "trail_mm", "max_gap_ms", "written", "loop_closure", "anchors", "image",
                "graph_version", "graph_written", "graph_why", "separation", "correction")}}
            self.event("mapping_finish", session=rec.id, kind=kind, places=report["places"], trail_mm=report["trail_mm"],
                       written=",".join(map(str, report["written"])) or "none",
                       loop_mm=report["loop_closure"].get("dist_mm", "none"))
            return self.map_last

    def _anchor_ids(self):
        return sorted(i for i, t in self.tag_info.items() if t.get("role") == "anchor")

    def map_build(self, d, write_tags="unset", state=True):
        """Build the house graph from a session folder (housegraph.finish): anchors that pass are written with this
        robotd's tag_set, the graph to the state folder's house_graph.json (state false: the session folder only)."""
        return housegraph.finish(d, self.printed[0], self._anchor_ids(), self.map.snapshot()["tags"],
                                 write_fn=lambda i, x, y, h: self.op_tag_set(i, x, y, h), write_tags=write_tags,
                                 state_dir=self.state_dir if state else None, run_dir=self.run_dir,
                                 t_now=self.clock.ms())

    def map_correct_anchors(self, rec, write_tags="all"):
        """Finish of an anchor pass: the correction of the base session with all its anchor passes, the graph
        updated, the anchors within s5_validation written with tag_set."""
        from robot import mapcorrect
        base = mapping.find_session(rec.info.get("base"), dirs=(self.maps_dir, *mapping.OLD_MAPS_DIRS))
        sess = mapping.load_session(rec.dir)
        out = {"places": 0, "trail_mm": round(housegraph.cumulative(sess["trail"])[-1]) if sess["trail"] else 0,
               "max_gap_ms": housegraph.gaps(sess["trail"])[0], "written": [], "image": None, "graph_version": None,
               "loop_closure": {"reported": False, "why": "an anchor pass"}, "anchors": {}}
        if base is None:
            out["correction"] = {"error": f"base session {rec.info.get('base')} not found"}
            return out
        extra = mapcorrect.anchor_sessions_of(base.name, dirs=(self.maps_dir, *mapping.OLD_MAPS_DIRS))
        if rec.dir not in extra:
            extra.append(rec.dir)
        rep = mapcorrect.correct(base, extra, home_id=self.printed[0], anchor_ids=self._anchor_ids())
        stored = {t["id"]: t for t in self.map.snapshot()["tags"]}
        written = []
        for i, e in rep["anchors"].items():
            src = stored.get(int(i), {}).get("source")
            if e.get("ok") and write_tags != "none" and not (write_tags == "unset" and src not in (None, "unset")):
                self.op_tag_set(int(i), e["x_mm"], e["y_mm"], e["heading_deg"])
                written.append(int(i))
        rep["written"] = written
        g, why = mapcorrect.update_state_graph(self.state_dir, rep, mapcorrect.mapping.load(), written)
        (Path(base) / mapcorrect.OUT / "correction.json").write_text(json.dumps(mapcorrect.public(rep), indent=1) + "\n")
        v = rep["validation"]
        out.update(written=written, graph_version=g and g["version"], graph_written=g is not None, graph_why=why,
                   anchors={k: {kk: a.get(kk) for kk in ("x_mm", "y_mm", "heading_deg", "sd_mm", "sd_heading_deg", "n",
                                                          "n_heading", "ok", "why")} | {"role": "anchor"}
                            for k, a in rep["anchors"].items()},
                   correction={"base": base.name, "anchor_sessions": rep["anchor_sessions"],
                               "loop_before_mm": v["loop_closure"]["before"].get("dist_mm"),
                               "loop_held_out_mm": v["loop_closure"]["after_held_out"].get("dist_mm"),
                               "image": rep.get("image")})
        return out

    def map_check(self, d):
        """Finish of a check drive: the session's own report (housegraph.finish into the session folder only) and
        its repeat passes, nothing written."""
        from robot import mapcorrect
        rep = self.map_build(d, "none", state=False)
        sess = mapping.load_session(d)
        tr = sorted(sess["trail"], key=lambda r: r["t"])
        rep["separation"] = mapcorrect.separation([r["t"] for r in tr], [(r["x"], r["y"], r["h"]) for r in tr],
                                                  mapping.load())
        rep["graph_written"] = False
        return rep

    # ---------------- main loop ----------------
    def run(self, minutes):
        hello = self.connect()
        self.write_meta(hello)
        git = git_commit() or "unknown"
        self.event("connected", fw=hello[2]["fw"], proto=hello[2]["proto"], t0lat=hello[2].get("t0lat", 150),
                   gscale=hello[2].get("gscale", 1.0), git=git, dirty=int(git.endswith("-dirty")), max_speed=self.max_speed, wheels=wheels.active(),
                   camera_h=round(wheels.camera_height_mm(), 1), camera_pitch=wheels.camera_pitch_deg())
        self.event("pose_filter_config", **self.pf_cfg, anchors=",".join(map(str, sorted(self.anchor_tag_ids)))
                   or "none", **({"error": self.pf_cfg_error.replace(" ", "_")[:200]} if self.pf_cfg_error else {}))
        try:                            # the go_home tuning as it stands at start (each go_home logs its own too)
            self.event("go_home_config", **gohome.load())
        except ValueError as e:
            self.event("go_home_config", error=str(e)[:200])
        if self.state_dir:
            self.control = ControlServer(self.state_dir / SOCKET_NAME, self.dispatch)
            self.event("control_open", path=self.control.path)
        self.br.note(event="robotd_start", exercise=int(self.exercise))
        threading.Thread(target=self._esp32_watch, daemon=True, name="esp32_watch").start()
        if self.vision:
            self.vision.start()
            self.event("vision_on", source=self.vision.info.get("device"))
        print(f"robotd: {hello[1]}. {'Exercising' if self.exercise else 'Holding REMOTE'}"
              f"{f' for {minutes} min' if minutes else ' until Ctrl+C'}.", flush=True)
        ex = threading.Thread(target=self.exercise_loop, daemon=True) if self.exercise else None
        if ex:
            ex.start()
        if self.film:
            threading.Thread(target=self.film_loop, daemon=True, name="film").start()
            self.event("film_on", grid_hz=FILM_GRID_HZ)
        t_end = time.monotonic() + minutes * 60 if minutes else None
        next_st = next_health = time.monotonic()
        while not self.stop.is_set():
            now = time.monotonic()
            if t_end and now >= t_end:
                break
            if self.br.error:
                self.latch("serial_error", detail=self.br.error.replace(" ", "_")[:120])
                if not self.try_reopen():
                    self.stop.wait(RECONNECT_S)
                continue
            if now >= next_st:
                self._camera_watch()
                try:
                    self.br.send("STATUS")
                except BridgeError:
                    continue
                fast = self.liftwatch is not None and self.liftwatch.fast()
                next_st = max(next_st + (self.pf_cfg["lift_status_ms"] if fast else STATUS_MS) / 1000,
                              now if fast else next_st)
            if now >= next_health:
                self.health()
                next_health += HEALTH_S
            if self.find_hold_until and now > self.find_hold_until and self.beh is None:
                self._find_release("timeout")
            self.stop.wait(max(0.0, min(next_st, next_health) - time.monotonic()))
        self.stop.set()
        if ex:
            ex.join(timeout=5)
        self.shutdown()

    def try_reopen(self):
        """The port failed: close it and try once to open it again. Stays latched (no MODE REMOTE).
        One try per call, so the main loop still sees the deadline and SIGTERM while the port is gone."""
        try:
            self.br.close(stop=False)
        except Exception:                       # noqa: BLE001 - the port is already broken
            pass
        try:
            self.open_bridge()
            self.event("serial_reopened")
            return True
        except Exception as e:                  # noqa: BLE001 - pyserial raises several types
            self.event("reopen_failed", detail=str(e).replace(" ", "_")[:120])
            return False

    def shutdown(self):
        if self.control:
            self.control.close()
            self.control = None
        rec = self.mapping
        if rec is not None:                     # unfinished: the files stay; pi/tools/mapping.py build makes the graph
            self.mapping = None
            rec.stop.set()
            rec.info["unfinished"] = "robotd_shutdown"
            rec.close(self.clock.ms())
            self.event("mapping_unfinished", session=rec.id)
        if self.vision:
            self.vision.close()
        if self.pihealth is not None:
            self.pihealth.close()
        if self.clog:
            self.clog.close()
        br = self.br
        clean = False
        if br and not br.error:
            br.note(event="robotd_stop")
            self.health()
            mark = br.mark()
            try:
                self.expect_mode = "IDLE"
                s, m = br.send("STOP", "MODE IDLE")
                hello = br.wait_for(lambda x: x["type"] == "HELLO", 1.0, mark)
                clean = bool(br.wait_reply(s) and br.wait_reply(m) and s.acked and m.acked
                             and hello and hello[2]["mode"] == "IDLE")
            except BridgeError:
                pass
            br.close(stop=False)
        self.event("shutdown", clean=int(clean), latched=self.latched or "none", cycles=self.cycles,
                   step_failures=self.step_failures)
        self.log.close()
        print(f"robotd: stopped ({'clean' if clean else 'NOT clean'}). Run folder {self.run_dir}", flush=True)
        return clean


def main(argv=None, runs_dir=None, stop_event=None, setup=None):
    """setup: optional callback(Robotd) before the run starts, for example to subscribe to events."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--minutes", type=float, default=0, help="stop after this long (default: run until stopped)")
    ap.add_argument("--exercise", action="store_true", help="bench pattern of VEL, STOP, BRAKE, GRID (wheels up)")
    ap.add_argument("--tag", default="s07")
    ap.add_argument("--state-dir", default=None, help=f"map.json, mission.json and robotd.sock (default "
                    f"{worldmap.STATE_DIR}; a test's runs_dir/state when runs_dir is given)")
    ap.add_argument("--voice", default="auto", help="auto: speak through a USB speaker when one is plugged in, "
                    "always save the clips (run folder voice/); wav: clips only; off: no voice; or an ALSA card number")
    ap.add_argument("--volume", type=int, default=int(os.environ.get("ROBOT_SPEAKER_VOLUME", 80)), metavar="PERCENT",
                    help="the USB speaker's volume, set at voice start (default 80, or $ROBOT_SPEAKER_VOLUME); "
                    "-1 leaves it")
    ap.add_argument("--max-speed", type=int, default=SPEED_CAP_MM_S, metavar="MM_S",
                    help=f"speed cap of go_to_tag and follow_path, {gototag.CREEP_MM_S} to {gototag.VMAX_MM_S} mm/s "
                    f"(default {SPEED_CAP_MM_S}, this week's cap)")
    ap.add_argument("--camera", nargs="?", const="camera", default=None, metavar="DEVICE_OR_FOLDER",
                    help="run the vision loop (AprilTags, about 10 Hz): the camera, another video device, or a folder "
                    "of saved JPEGs played in a loop")
    ap.add_argument("--yolo", action="store_true", help="with --camera: YOLO on every frame (run robotd with "
                    "pi/tools/vpython, the YOLO venv): objects for scan_360, approach_object and the world state")
    ap.add_argument("--save-frames", action="store_true", help="with --yolo: save the frames of every scan_360 and "
                    "approach_object to the run's frames/ (recorded clips for replays)")
    ap.add_argument("--film", action="store_true", help="with --camera: save frames for the whole of every voice run "
                    "(the voice adapter brackets each run: the op film) and ask GRID at 5 Hz meanwhile; takes.jsonl "
                    "lists the takes (filming, 2026-11-01)")
    ap.add_argument("--tags", choices=("full", "test"), default=os.environ.get("ROBOT_TAGS") or None,
                    help="which printed tags play home and the doorway, overriding tags.yaml in_use without editing "
                    "it: full = 0 and 1, test = 10 and no doorway; anchors 11 to 13 correct the pose either way "
                    "(default: $ROBOT_TAGS, else tags.yaml)")
    ap.add_argument("--runs-dir", default=None, help="where the run folder goes (default ~/runs; tests)")
    ap.add_argument("--maps-dir", default=None, help=f"where mapping sessions go (default {mapping.MAPS_DIR}, whatever "
                    "--runs-dir says; a test's runs_dir/maps when main() is given runs_dir)")
    args = ap.parse_args(argv)

    state_dir = Path(args.state_dir) if args.state_dir else (Path(runs_dir) / "state" if runs_dir
                                                             else worldmap.STATE_DIR)
    test_runs = runs_dir                # a test's folder (main's argument): its sessions go there too
    runs_dir = runs_dir or args.runs_dir
    extra = {"tool": "robotd", "port": args.port, "args": vars(args)}
    run_id, run_dir = new_run(args.tag, extra, frames=False, **({"runs_dir": runs_dir} if runs_dir else {}))
    print(f"run_id={run_id}  folder={run_dir}", flush=True)
    if not gototag.CREEP_MM_S <= args.max_speed <= gototag.VMAX_MM_S:
        ap.error(f"--max-speed must be {gototag.CREEP_MM_S} to {gototag.VMAX_MM_S}")
    d = Robotd(args.port, run_dir, run_id, PiClock(), exercise=args.exercise, state_dir=state_dir,
               max_speed=args.max_speed, tags_in_use=args.tags)
    # Sessions go to ~/maps (mapping.MAPS_DIR), where every tool looks first. Until 2026-11-13 --runs-dir (demo_up passes
    # it) also moved them, to ~/runs/maps: the tools still find sessions there (mapping.find_session).
    d.maps_dir = Path(args.maps_dir) if args.maps_dir else (Path(test_runs) / "maps" if test_runs else mapping.MAPS_DIR)
    if not test_runs:
        from robot import pihealth
        d.pihealth = pihealth.Poller(on_change=d._pi_power_change)
        h = d.pihealth.reader()
        d.event("pi_health", temp_c=h["temp_c"], throttled=h["throttled"], pi_5v=h["ext5v_v"],
                flags="+".join(h["throttle_flags"]) or "none")
    try:
        d.open_state()
        if args.camera:
            from robot import tagloop
            src = (tagloop.FolderTagSource(d.clock, args.camera) if Path(args.camera).is_dir() else
                   tagloop.CameraTagSource(d.clock, None if args.camera == "camera" else args.camera))
            yolo = None
            if args.yolo:
                from robot.objects import YoloObjects
                # Loaded and warmed up (one predict) here, before d.run() opens the serial link: the first predict
                # holds the GIL for seconds and starved the bridge's HB thread into an ESP32 watchdog trip
                # (run 20261031-090300-demo). Steady-state frames left HB gaps under 110 ms in that run.
                yolo = YoloObjects(d._tof_for_fuse)
                det = yolo.detector
                d.event("yolo_ready", model=getattr(det, "name", None),
                        imgsz="x".join(str(v) for v in getattr(det, "imgsz", ())) or None, conf_min=getattr(det, "conf", None), load_ms=getattr(det, "load_ms", None),
                        warmup_ms=getattr(det, "warmup_ms", None))
            d.vision = tagloop.TagLoop(src, d.on_tags, run_dir, objects=yolo, on_objects=d.on_objects if yolo else None)
            d.save_frames = bool(args.yolo and args.save_frames)
            d.film = bool(args.film)
        elif args.yolo:
            raise ValueError("--yolo needs --camera")
        elif args.film:
            raise ValueError("--film needs --camera")
    except (worldmap.MapError, ValueError, RuntimeError) as e:
        d.event("failed", detail=str(e).replace(" ", "_")[:200])
        print(f"robotd: FAILED: {e}", flush=True)
        return 1
    if stop_event is not None:
        d.stop = stop_event
    if setup:
        setup(d)
    speaker = None
    if args.voice != "off":
        from robot.voice import Speaker
        speaker = Speaker(run_dir, d.clock, play=args.voice, volume=None if args.volume < 0 else args.volume)
        speaker.start(d.subscribe(maxsize=50))
        d.speaker = speaker
        v = speaker.volume_set
        print(f"robotd: voice {'on card ' + speaker.card if speaker.card else 'clips only (no USB speaker)'}"
              + (f", {v[0]} {v[1]}%" if isinstance(v, tuple) else (f", volume {v}" if v else "")), flush=True)
    d.event("start", run_id=run_id, port=args.port, exercise=int(args.exercise), minutes=args.minutes)
    if threading.current_thread() is threading.main_thread():
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: d.stop.set())
    try:
        d.run(args.minutes)
    except BridgeError as e:
        d.event("failed", detail=str(e).replace(" ", "_")[:200])
        print(f"robotd: FAILED: {e}", flush=True)
        if d.br:
            d.br.close(stop=False)
        if d.vision:
            d.vision.close()
        return 1
    finally:
        if speaker:
            speaker.close()
    return 0 if d.latched is None else 2


if __name__ == "__main__":
    sys.exit(main())
