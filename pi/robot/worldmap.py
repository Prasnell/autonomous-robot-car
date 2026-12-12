"""The map, the mission state and the world-state text (docs/world-state.md, map/2, mission/2, world-state/2).

The Pi owns these files; a model never holds the only copy. Both live in the state folder (default ~/robot_state),
not in a run folder, so they outlast runs. Every write goes to a temporary file first and is then renamed over the
old one, so a crash mid-write leaves the previous version. Each write raises `version` by one. A file whose
`schema` this code does not know is refused (MapError), never guessed at.

Frame (decided 2026-10-22): the home tag is the map origin. The home frame is the home tag's floor frame, the same
one robot/tags.py gives the car's pose in: origin on the floor under the tag's center, x out of the wall along the
tag's normal, y to the left for someone standing at the tag looking out, heading counter-clockwise from x. The car
docked at home faces the tag, so its heading there is 180.

Tags: the home tag is fixed at (0, 0, 0). The doorway tag's pose (where its center is and which way its face
points, heading_deg of its normal) is measured by tape and entered with set_tag(); until then its source is
`unset` and a sighting of it does not correct the pose. A sighting of a tag with a known pose gives the car's pose
in the home frame (car_pose_from_tag).

Anchor tags (2026-11-08, pi/config/tags.yaml role anchor): fixed wall tags that only correct the pose. The map keeps
one entry per anchor under its printed id (added to an existing map at load, `unset`), entered by tape with set_tag
like the doorway. An anchor never gets a landmark, so nothing can drive to it.
"""

import json
import math
import os
import threading
from datetime import datetime
from pathlib import Path

from robot import wheels

STATE_DIR = Path.home() / "robot_state"
MAP_SCHEMA = "map/2"
MISSION_SCHEMA = "mission/2"
WORLD_SCHEMA = "world-state/2"

KINDS = ("home", "object", "furniture", "doorway")
SOURCES = ("yolo", "claude", "tag", "measured")
MISSION_STATUS = ("active", "done", "failed", "cancelled")
NAV_STATES = ("idle", "navigating", "approaching", "docking", "returning")
MERGE_MM = 500                  # a detection this close to a landmark of the same class is the same landmark
COORD_MAX_MM = 100000           # the POSE SET limit in protocol.md
LABEL_MAX = 60
TEXT_MAX = 500

# The car docked at home: front-most point HOME_STANDOFF_MM from the tag face, facing it. The pose point is the
# rear axle midpoint (the encoder pose origin). Rear axle to front-most point (the front tyres): the wheel set's,
# robot/wheels.py front_mm() (205 on set B, 212 on set C).
HOME_STANDOFF_MM = 75


def home_spot():
    """The rear axle's pose docked at home, on the wheel set on the car now: (280, 0, 180) on set B."""
    return (HOME_STANDOFF_MM + wheels.front_mm(), 0, 180)


class MapError(Exception):
    pass


def now_iso():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def wrap_deg(h):
    return (h + 180.0) % 360.0 - 180.0


def write_atomic(path, obj):
    path = Path(path)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w") as f:
        f.write(json.dumps(obj, indent=2) + "\n")
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def read_checked(path, schema):
    try:
        d = json.loads(Path(path).read_text())
    except ValueError as e:
        raise MapError(f"{path}: not valid JSON ({e})") from e
    if d.get("schema") != schema:
        raise MapError(f"{path}: schema {d.get('schema')!r}, this code reads {schema!r}. Refusing it")
    return d


def _num(v, name, lo=-COORD_MAX_MM, hi=COORD_MAX_MM):
    try:
        f = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number") from None
    if not math.isfinite(f) or not lo <= f <= hi:
        raise ValueError(f"{name} must be within {lo} to {hi}")
    return f


def _text(v, name, n=LABEL_MAX):
    if not isinstance(v, str) or not v.strip():
        raise ValueError(f"{name} must be non-empty text")
    if len(v) > n:
        raise ValueError(f"{name} longer than {n} characters")
    return v.strip()


class MapStore:
    """map.json. Thread-safe; every change is written at once."""

    def __init__(self, path, tag_sizes=None, anchors=None):
        """tag_sizes: {id: (role, size_mm)} for the home (0) and doorway (1) tags, from pi/config/tags.yaml.
        anchors: {printed id: size_mm} of the anchor tags; each missing from the map is added, unset."""
        self.path = Path(path)
        self.lock = threading.Lock()
        sizes = tag_sizes or {0: ("home", 325.1), 1: ("doorway", 325.1)}
        if self.path.exists():
            self.d = read_checked(self.path, MAP_SCHEMA)
        else:
            self.d = {"schema": MAP_SCHEMA, "version": 0, "frame": "home_tag", "updated_t": None, "next_id": 1,
                      "tags": [{"id": 0, "role": sizes[0][0], "size_mm": sizes[0][1], "x_mm": 0, "y_mm": 0,
                                "heading_deg": 0, "source": "origin"},
                               {"id": 1, "role": sizes[1][0], "size_mm": sizes[1][1], "x_mm": None, "y_mm": None,
                                "heading_deg": None, "source": "unset"}],
                      "landmarks": []}
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self._new_landmark("home", "home", "home", 0, 0, 1.0, "tag", tag=0)
            self._add_anchors(anchors)
            self._save()
            return
        if self._add_anchors(anchors):
            self._save()

    def _add_anchors(self, anchors):
        """Add an unset entry for each anchor not in the map yet; True if any was added. The ids that are there
        already keep their measured pose (a re-taped anchor is entered again with set_tag)."""
        have = {t["id"] for t in self.d["tags"]}
        new = [int(i) for i in sorted(anchors or {}) if int(i) not in have]
        for i in new:
            self.d["tags"].append({"id": i, "role": "anchor", "size_mm": float(anchors[i]), "x_mm": None,
                                   "y_mm": None, "heading_deg": None, "source": "unset"})
        return bool(new)

    # ---------------- reading ----------------
    @property
    def version(self):
        return self.d["version"]

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.d))

    def tag(self, tag_id):
        for t in self.d["tags"]:
            if t["id"] == tag_id:
                return t
        return None

    def landmark(self, lid):
        for lm in self.d["landmarks"]:
            if lm["id"] == lid:
                return lm
        return None

    def car_pose_from_tag(self, tag_id, x, y, theta):
        """The car's home-frame pose from its pose in a tag's floor frame, or None if the tag's pose is unknown."""
        with self.lock:
            t = self.tag(tag_id)
            if t is None or t["source"] == "unset":
                return None
            H = math.radians(t["heading_deg"])
            return (t["x_mm"] + x * math.cos(H) - y * math.sin(H),
                    t["y_mm"] + x * math.sin(H) + y * math.cos(H),
                    wrap_deg(t["heading_deg"] + theta))

    # ---------------- changing ----------------
    def _save(self):
        self.d["version"] += 1
        self.d["updated_t"] = now_iso()
        write_atomic(self.path, self.d)

    def _new_landmark(self, label, cls, kind, x, y, conf, source, run_id=None, tag=None):
        lm = {"id": f"L{self.d['next_id']}", "label": label, "class": cls, "kind": kind,
              "x_mm": round(x), "y_mm": round(y), "conf": round(conf, 2), "seen_count": 1,
              "last_seen_run": run_id, "source": source}
        if tag is not None:
            lm["tag"] = tag
        self.d["next_id"] += 1
        self.d["landmarks"].append(lm)
        return lm

    def set_tag(self, tag_id, x, y, heading):
        """Enter a tag's measured pose in the home frame. The home tag is the origin and cannot be moved. Also
        keeps a doorway landmark at the tag's position (kind doorway, source tag); an anchor gets none."""
        tag_id = int(tag_id)
        x, y = _num(x, "x_mm"), _num(y, "y_mm")
        heading = wrap_deg(_num(heading, "heading_deg", -3600, 3600))
        with self.lock:
            t = self.tag(tag_id)
            if t is None:
                raise ValueError(f"tag {tag_id} is not in the map (known: {[t['id'] for t in self.d['tags']]})")
            if t["source"] == "origin":
                raise ValueError(f"tag {tag_id} is the home tag, the map origin; it stays at 0, 0, 0")
            t.update(x_mm=round(x), y_mm=round(y), heading_deg=round(heading, 1), source="measured")
            if t["role"] == "anchor":           # pose correction only: no landmark, nothing to drive to
                self._save()
                return dict(t)
            lm = next((m for m in self.d["landmarks"] if m.get("tag") == tag_id), None)
            if lm is None:
                lm = self._new_landmark(t["role"], t["role"], "doorway" if t["role"] == "doorway" else "object",
                                        x, y, 1.0, "tag", tag=tag_id)
            lm.update(x_mm=round(x), y_mm=round(y))
            self._save()
            return dict(t)

    def observe(self, label, cls, kind, x, y, conf, source="yolo", run_id=None):
        """A detection in the home frame. Merges with a landmark of the same class within MERGE_MM (position
        averaged by sightings, seen_count raised), else adds one. Returns (landmark, merged)."""
        label, cls = _text(label, "label"), _text(cls, "class")
        if kind not in KINDS or kind == "home":
            raise ValueError(f"kind must be one of {[k for k in KINDS if k != 'home']}")
        if source not in ("yolo", "claude"):
            raise ValueError("source must be yolo or claude")
        x, y, conf = _num(x, "x_mm"), _num(y, "y_mm"), _num(conf, "conf", 0, 1)
        with self.lock:
            best = None
            for lm in self.d["landmarks"]:
                if lm["class"] == cls and lm["kind"] != "home" and "tag" not in lm:
                    dd = math.hypot(lm["x_mm"] - x, lm["y_mm"] - y)
                    if dd <= MERGE_MM and (best is None or dd < best[0]):
                        best = (dd, lm)
            if best:
                lm = best[1]
                n = min(lm["seen_count"], 9)        # cap the weight so a moved object can still move its landmark
                lm.update(x_mm=round((lm["x_mm"] * n + x) / (n + 1)), y_mm=round((lm["y_mm"] * n + y) / (n + 1)),
                          conf=round(max(lm["conf"], conf), 2), seen_count=lm["seen_count"] + 1,
                          last_seen_run=run_id)
                merged = True
            else:
                lm = self._new_landmark(label, cls, kind, x, y, conf, source, run_id)
                merged = False
            self._save()
            return dict(lm), merged

    def label(self, lid, label):
        """A model names a landmark (for example "kitchen cabinet"). source becomes claude."""
        label = _text(label, "label")
        with self.lock:
            lm = self.landmark(lid)
            if lm is None:
                raise KeyError(lid)
            if lm["kind"] == "home":
                raise ValueError("the home landmark keeps its name")
            lm.update(label=label, source="claude")
            self._save()
            return dict(lm)

    # ---------------- text ----------------
    def summary_lines(self, n=12):
        with self.lock:
            d = self.d
            out = [f"map: version={d['version']} landmarks={len(d['landmarks'])}"]
            for lm in d["landmarks"][:n]:
                out.append(f"  {lm['id']} {lm['label']:<10} x={lm['x_mm']} y={lm['y_mm']} seen={lm['seen_count']}"
                           + (f" tag={lm['tag']}" if "tag" in lm else ""))
            if len(d["landmarks"]) > n:
                out.append(f"  ... {len(d['landmarks']) - n} more (list_landmarks)")
            tags = []
            for t in d["tags"]:
                tags.append(f"{t['id']} {t['role']} " + ("unset" if t["source"] == "unset" else
                            f"x={t['x_mm']} y={t['y_mm']} h={t['heading_deg']:g}"))
            out.append("tags: " + "; ".join(tags))
            return out


class MissionStore:
    """mission.json: the one current mission (or none yet)."""

    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.Lock()
        if self.path.exists():
            self.d = read_checked(self.path, MISSION_SCHEMA)
        else:
            self.d = {"schema": MISSION_SCHEMA, "version": 0, "mission_id": None, "text": None, "status": None,
                      "target": None, "nav_state": "idle", "last_action": None, "failure_count": 0,
                      "updated_t": None, "missions_started": 0}

    @property
    def version(self):
        return self.d["version"]

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.d))

    def _save(self):
        self.d["version"] += 1
        self.d["updated_t"] = now_iso()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        write_atomic(self.path, self.d)

    def start(self, text, target=None):
        text = _text(text, "text", TEXT_MAX)
        with self.lock:
            if self.d["status"] == "active":
                raise ValueError(f"mission {self.d['mission_id']} is still active; finish it first")
            n = self.d["missions_started"] + 1
            self.d.update(mission_id=f"m-{n:04d}", text=text, status="active", target=target, nav_state="idle",
                          last_action=None, failure_count=0, missions_started=n)
            self._save()
            return dict(self.d)

    def update(self, **kw):
        """nav_state, target, last_action ({tool, args, result}), failure (True adds one to failure_count)."""
        with self.lock:
            if self.d["status"] != "active":
                raise ValueError("no active mission")
            if "nav_state" in kw:
                if kw["nav_state"] not in NAV_STATES:
                    raise ValueError(f"nav_state must be one of {NAV_STATES}")
                self.d["nav_state"] = kw["nav_state"]
            if "target" in kw:
                self.d["target"] = kw["target"]
            if "last_action" in kw:
                self.d["last_action"] = kw["last_action"]
            if kw.get("failure"):
                self.d["failure_count"] += 1
            self._save()
            return dict(self.d)

    def finish(self, status):
        if status not in MISSION_STATUS[1:]:
            raise ValueError(f"status must be one of {MISSION_STATUS[1:]}")
        with self.lock:
            if self.d["status"] != "active":
                raise ValueError("no active mission")
            self.d.update(status=status, nav_state="idle")
            self._save()
            return dict(self.d)

    def restarted(self):
        """robotd restarted: nothing is moving, so an active mission's nav_state goes back to idle.
        Returns True if that changed the file."""
        with self.lock:
            if self.d["status"] == "active" and self.d["nav_state"] != "idle":
                self.d["nav_state"] = "idle"
                self._save()
                return True
            return False

    def lines(self):
        with self.lock:
            d = self.d
            if not d["mission_id"]:
                return ["mission: none"]
            la = d["last_action"]
            act = "none"
            if la:
                args = " ".join(str(v) for v in (la.get("args") or {}).values())
                act = f"{la.get('tool')} {args}".strip() + f" -> {la.get('result')}"
            return [f"mission: id={d['mission_id']} status={d['status']}", f"  text: {d['text']}",
                    f"  target: {d['target'] or 'none'}", f"  nav: {d['nav_state']}", f"  last_action: {act}",
                    f"  failures: {d['failure_count']}"]


def world_state_text(run_id, t_pi, pose, robot, tof, mission, visible, mapstore, obstacle_lines=None):
    """The get_world_state text (docs/world-state.md). pose: {x, y, h, age_ms, src} or None; robot: {mode,
    preset, cmd, last_event, latched}; tof: {l, c, r, age_ms} or None; visible: [{label, bearing, dist, src,
    conf}] nearest first; obstacle_lines: the "obstacles ahead" block (robot/obstacles.py lines()), or None."""
    out = [f"schema: {WORLD_SCHEMA}", f"run: {run_id}", f"t_pi: {t_pi}", ""]
    if pose:
        out.append(f"pose: x={pose['x']} y={pose['y']} h={float(pose['h']):.1f} age_ms={pose['age_ms']} "
                   f"src={pose['src']}")
        if pose.get("heading") == "unknown":
            out.append(f"heading: unknown, so x, y and h are not in the home frame yet ({pose.get('heading_note')})")
        H = math.radians(float(pose["h"]))
        front = wheels.front_mm()
        out.append(f"front: x={pose['x'] + front * math.cos(H):.0f} "
                   f"y={pose['y'] + front * math.sin(H):.0f} (the front tyres' centre, "
                   f"{front:g} mm ahead of the pose point)")
    else:
        out.append("pose: unknown")
    out.append(f"robot: mode={robot.get('mode')} preset={robot.get('preset')} cmd={robot.get('cmd')} "
               f"last_event={robot.get('last_event')}" + (f" latched={robot['latched']}" if robot.get("latched")
                                                          else ""))
    out.append(f"tof: l={tof['l']} c={tof['c']} r={tof['r']} age_ms={tof['age_ms']}" if tof else "tof: none")
    if obstacle_lines is not None:
        out += obstacle_lines
    out += [""] + mission.lines() + [""]
    out.append("visible:" if visible else "visible: none")
    for v in visible or []:
        out.append(f"  {v['label']}  bearing={v['bearing']:.0f} dist={v['dist']:.0f} src={v['src']} "
                   f"conf={v['conf']:.2f}")
    out += [""] + mapstore.summary_lines()
    return "\n".join(out) + "\n"
