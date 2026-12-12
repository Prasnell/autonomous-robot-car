"""Recorded YOLO detections played back as the vision loop's object stage (tests on recorded clips, no YOLO load).

A cache file holds, per saved frame of a clip, what the real detector (yolo26n NCNN, robot/vision.py Detector) found:
one JSON line {"clip": run id, "frame": file name, "dets": [[class, conf, [x1, y1, x2, y2]], ...]}. Built once with
the YOLO venv (pi/tools/vpython pi/test_find_replay.py --build), then committed, so the tests need no model.
ReplayObjects gives robotd's TagLoop the detections of the frame its FolderTagSource is showing, with bearing and
distance from the real lens model (robot/vision.py fuse; no ToF: the clip's ToF is not recorded).
"""

import json
from pathlib import Path

from robot.lens import Lens
from robot.vision import Obj, fuse

CACHE = Path(__file__).resolve().parent / "recorded" / "gtt_clips_yolo.jsonl"


def load(path=CACHE):
    """{(clip, frame): [(cls, conf, box)]}"""
    out = {}
    for ln in Path(path).read_text().splitlines():
        if ln.strip():
            r = json.loads(ln)
            out[(r["clip"], r["frame"])] = [(c, p, tuple(b)) for c, p, b in r["dets"]]
    return out


def build(clips, runs_dir, path=CACHE, detector=None):
    """Run the real detector on every saved frame of the clips and write the cache."""
    import cv2
    from robot.vision import Detector
    det = detector or Detector()
    n = 0
    with open(path, "w") as f:
        for clip in clips:
            for fp in sorted((Path(runs_dir) / clip / "frames").glob("*.jpg")):
                im = cv2.imread(str(fp))
                if im is None or im.shape[1] != 640:
                    continue
                dets = [[c, round(p, 3), [round(v, 1) for v in b]] for c, p, b in det(im)]
                f.write(json.dumps({"clip": clip, "frame": fp.name, "dets": dets}) + "\n")
                n += 1
    return n


class ReplayObjects:
    def __init__(self, src, clip, cache=None, lens=None):
        """src: the FolderTagSource playing the clip's frames (its .name is the frame shown)."""
        self.src, self.clip = src, clip
        self.cache = cache if cache is not None else load()
        self.lens = lens or Lens()

    def __call__(self, t_pi, frame):
        dets = self.cache.get((self.clip, getattr(self.src, "name", None)), [])
        out = []
        for cls, conf, box in dets:
            b = self.lens.bearing_deg((box[0] + box[2]) / 2, (box[1] + box[3]) / 2)
            out.append(fuse(Obj(cls, conf, box, b), self.lens, None, t_pi))
        return out, {"yolo": 0.0}
