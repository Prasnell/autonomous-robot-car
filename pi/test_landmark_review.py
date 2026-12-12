#!/usr/bin/env python3
"""The landmark review page (pi/tools/landmark_review.py, robot/landmarkreview.py) on a copy of the fixture house
in temporary folders: decisions, merges, the rebuilt graph, navigation on kept landmarks only, the page and publish."""
import json
import tempfile
import threading
import unittest
import urllib.request
from pathlib import Path
from unittest.mock import patch

from robot import housegraph, landmarkreview as lr, navigation as n
from tools import landmark_review as tool

FIXTURE = Path(__file__).parent / "fixtures/house_graph.json"


class ReviewTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.state, self.maps, self.backups = root / "state", root / "maps", root / "backups"
        self.state.mkdir()
        g = json.loads(FIXTURE.read_text())
        housegraph.Store(self.state).write(g)
        self.g = housegraph.Store(self.state).load()
        self.sess = self.maps / g["session"]
        lm = next(l for l in self.g["landmarks"] if l.get("source_frames"))
        self.lm = lm
        f = self.sess / lm["source_frames"][0]["file"]
        f.parent.mkdir(parents=True)
        from PIL import Image
        Image.new("RGB", (640, 360), (90, 120, 150)).save(f)
        self.r = tool.Review(self.state, map_dirs=(self.maps,), backups=self.backups)

    def tearDown(self):
        self.tmp.cleanup()

    def ids(self, label):
        return [l["id"] for l in self.g["landmarks"] if l["label"] == label]

    def test_decisions_and_rebuild(self):
        island, piano = self.ids("island")[0], self.ids("digital piano")[0]
        couch = self.ids("couch")[:2]
        self.r.decide(island, {"action": "keep"})
        self.r.decide(piano, {"action": "rename", "label": "  upright   piano "})
        self.r.decide(couch[1], {"action": "merge", "into": couch[0]})
        desk = self.ids("desk")[0]
        self.r.decide(desk, {"action": "exclude"})
        saved = json.loads((self.sess / lr.FILE).read_text())
        self.assertEqual(saved["schema"], lr.SCHEMA)
        self.assertEqual(saved["decisions"][piano]["label"], "upright piano")
        with self.assertRaises(ValueError):                 # a loop
            self.r.decide(couch[0], {"action": "merge", "into": couch[1]})
        with self.assertRaises(ValueError):                 # into an excluded one
            self.r.decide(island, {"action": "merge", "into": desk})
        self.assertEqual(self.r.review["decisions"][island]["action"], "keep")      # unchanged by the refusals
        with self.assertRaises(ValueError):
            self.r.decide(island, {"action": "rename", "label": ""})
        g = self.r.write_build()
        by = {l["id"]: l for l in g["landmarks"]}
        self.assertEqual(len(g["landmarks"]), len(self.g["landmarks"]))             # nothing deleted
        self.assertEqual((by[piano]["label"], by[piano]["recorded_label"]), ("upright piano", "digital piano"))
        self.assertEqual((by[couch[1]]["review"], by[couch[1]]["merged_into"]), ("merged", couch[0]))
        self.assertEqual(by[couch[0]]["merged_from"], [couch[1]])
        self.assertEqual(by[couch[0]]["review"], "keep")
        self.assertEqual(g["review"]["counts"]["exclude"], 1)
        # navigation on the reviewed graph: kept and renamed only
        names = {l["id"] for l in n.landmarks(g)}
        self.assertEqual(names, {island, piano, couch[0]})
        self.assertEqual(n.choose(g, "upright piano", (280, 0, 180))[0]["id"], piano)
        with self.assertRaises(ValueError):
            n.choose(g, "desk", (280, 0, 180))
        # undecided again: back to the recorded label on the next build
        self.r.decide(piano, None)
        self.assertEqual({l["id"]: l for l in self.r.build()["landmarks"]}[piano]["label"], "digital piano")
        # a rebuild from a reviewed graph starts from the recorded labels
        again = lr.apply(g, {"decisions": {}})
        self.assertEqual({l["id"]: l for l in again["landmarks"]}[piano]["label"], "digital piano")

    def test_destination_zone_and_triangulated_merge(self):
        """2026-11-23 list: a destination only (go_to_landmark yes, find_ball no), a zone override, and a merge
        re-triangulated from every member's rays; a rebuild restores the recorded values."""
        table, chair, wooden = self.ids("dining table")[0], self.ids("chair")[0], self.ids("wooden chair")[0]
        island = self.ids("island")[0]
        fam = next(z["id"] for z in self.g["zones"] if z["name"] == "living room")
        self.r.decide(table, {"action": "keep", "role": "destination"})
        self.r.decide(island, {"action": "keep", "zone": fam})
        self.r.decide(chair, {"action": "rename", "label": "piano chair"})
        self.r.decide(wooden, {"action": "merge", "into": chair})
        with self.assertRaises(ValueError):
            self.r.decide(wooden, {"action": "merge", "into": chair, "role": "destination"})
        g = self.r.build()
        by = {l["id"]: l for l in g["landmarks"]}
        self.assertEqual(by[chair]["merge_fit"]["method"], "triangulated_all")
        self.assertEqual(by[chair]["merge_fit"]["rays_used"], len(by[chair]["source_frames"])
                         + len(by[wooden]["source_frames"]))
        self.assertEqual(by[chair]["recorded"]["x_mm"], self.lmap()[chair]["x_mm"])
        lms = {l["id"]: l for l in n.landmarks(g)}
        self.assertEqual(lms[island]["zone_name"], "living room")
        home = (280, 0, 180)
        self.assertEqual(n.choose(g, "dining table", home)[0]["id"], table)
        with self.assertRaisesRegex(ValueError, "destination only"):
            n.choose(g, "dining table", home, find=True)
        self.assertEqual(n.choose(g, "piano chair", home, find=True)[0]["id"], chair)
        with self.assertRaisesRegex(ValueError, "unknown"):
            n.choose(g, "spaceship", home, find=True)
        again = {l["id"]: l for l in lr.apply(g, {"decisions": {}})["landmarks"]}
        self.assertEqual((again[chair]["x_mm"], again[chair]["label"]), (self.lmap()[chair]["x_mm"], "chair"))
        self.assertNotIn("role", again[table])
        self.assertEqual(again[island].get("zone"), self.lmap()[island].get("zone"))

    def test_sightings_drop_move_new_and_flags(self):
        """The kitchen cabinet (lm16) has a sighting from p05 in the living room, 8 m off, that is really of the room
        divider (lm12) on the same bearing: the check flags it; moving it to the room divider re-triangulates both;
        a dropped or moved sighting goes back as recorded; a sighting can start a new landmark."""
        cfg = lr.load_config()
        self.r.decide("lm16", {"action": "keep"})
        self.r.decide("lm12", {"action": "keep"})
        flagged = {f["id"]: f for f in lr.flags(self.r.build(), self.g, self.r.review, cfg)}
        self.assertIn("lm16/0", [x["key"] for x in flagged["lm16"]["suspects"]])
        self.assertIn("living room", flagged["lm16"]["suspects"][0]["why"])
        self.r.sighting("lm16/0", {"action": "move", "to": "lm12"})
        g = {l["id"]: l for l in self.r.build()["landmarks"]}
        self.assertEqual(g["lm12"]["merge_fit"]["rays"], 10)
        self.assertEqual(g["lm16"]["merge_fit"]["rays"], 1)          # p14 alone: a single-view estimate
        self.assertEqual(g["lm16"]["merge_fit"]["method"], "single_view_estimate")
        self.assertEqual(len(g["lm16"]["source_frames"]), 2)        # the recorded sightings untouched
        self.assertEqual(g["lm16"]["recorded"]["x_mm"], self.lmap()["lm16"]["x_mm"])
        saved = json.loads((self.sess / lr.FILE).read_text())
        self.assertEqual(saved["sightings"]["lm16/0"]["to"], "lm12")
        self.assertNotIn("lm16", {f["id"] for f in lr.flags(self.r.build(), self.g, self.r.review, cfg)})
        # a new landmark from a sighting, kept and navigable; put back: gone again
        self.r.sighting("lm12/8", {"action": "move", "new_label": "hall shelf"})
        built = self.r.build()
        new = next(l for l in built["landmarks"] if l.get("source") == "review")
        self.assertEqual((new["id"], new["label"], new["review"]), ("r001", "hall shelf", "keep"))
        self.assertIn("r001", {l["id"] for l in n.landmarks(built)})
        self.r.decide("r001", {"action": "rename", "label": "hall bookshelf"})
        self.r.sighting("lm12/8", None)
        self.assertNotIn("r001", self.r.review["new_landmarks"])
        self.assertFalse(any(l.get("source") == "review" for l in self.r.build()["landmarks"]))
        self.r.sighting("lm12/7", {"action": "drop"})
        self.assertEqual({l["id"]: l for l in self.r.build()["landmarks"]}["lm12"]["merge_fit"]["rays"], 9)
        with self.assertRaises(ValueError):
            self.r.sighting("lm12/99", {"action": "drop"})
        with self.assertRaises(ValueError):
            self.r.sighting("lm12/1", {"action": "move", "to": "lm12"})
        data = self.r.data()
        states = [s["state"] for s in next(l for l in data["landmarks"] if l["id"] == "lm12")["sightings"]]
        self.assertEqual(states.count("dropped"), 1)
        self.assertEqual(states.count("in"), 1)

    def test_best_subset_skips_a_weak_ray(self):
        """associate gives up when a grown set fails; the subset search keeps the rays that agree."""
        import numpy as np
        cfg, _ = lr._setup()
        def ray(o, target, place):
            o, t = np.array(o, float), np.array(target, float)
            return {"origin": o, "direction": (t - o) / np.linalg.norm(t - o), "place": place}
        rs = [ray((0, 0), (3000, 0), "a"), ray((0, 2000), (3000, 0), "b"), ray((3000, 3000), (3000, 0), "c"),
              ray((100, 100), (3000, 2500), "d")]                     # d points 2.4 m off
        sub, (pos, unc) = lr.best_subset(rs, cfg)
        self.assertEqual({r["place"] for r in sub}, {"a", "b", "c"})
        self.assertLess(np.linalg.norm(pos - np.array([3000, 0])), 50)

    def lmap(self):
        return {l["id"]: l for l in self.g["landmarks"]}

    def test_bulk_keep_and_zones(self):
        z = lr.zone_of(self.g, next(l for l in self.g["landmarks"] if l["label"] == "island"))
        k = self.r.bulk_keep(z)
        self.assertGreater(k, 1)
        self.assertEqual(self.r.bulk_keep(z), 0)

    def test_page_crop_and_publish(self):
        srv = tool.make_server(self.r, 0, "127.0.0.1")
        th = threading.Thread(target=srv.serve_forever, daemon=True)
        th.start()
        base = f"http://127.0.0.1:{srv.server_address[1]}"
        try:
            page = urllib.request.urlopen(base + "/").read().decode()
            self.assertIn("Landmark review", page)
            data = json.loads(urllib.request.urlopen(base + "/data").read())
            self.assertEqual(len(data["landmarks"]), sum(1 for l in self.g["landmarks"]))
            self.assertTrue(any(d["key"] for d in data["landmarks"]))
            jpg = urllib.request.urlopen(f"{base}/crop/{self.lm['id']}/0").read()
            self.assertEqual(jpg[:2], b"\xff\xd8")
            req = urllib.request.Request(base + "/decide", json.dumps(
                {"id": self.lm["id"], "decision": {"action": "keep"}}).encode(), {"Content-Type": "application/json"})
            self.assertTrue(json.loads(urllib.request.urlopen(req).read())["ok"])
            with patch.object(tool, "robotd_running", return_value=["123"]):
                req = urllib.request.Request(base + "/publish", b"{}", {"Content-Type": "application/json"})
                r = json.loads(urllib.request.urlopen(req).read())
                self.assertFalse(r["ok"])
                self.assertIn("robotd is running", r["lines"][-1])
            self.assertEqual(housegraph.Store(self.state).load()["version"], self.g["version"])
        finally:
            srv.shutdown()
        with patch.object(tool, "robotd_running", return_value=[]):
            ok, lines = self.r.publish()
        self.assertTrue(ok, lines)
        live = housegraph.Store(self.state).load()
        self.assertEqual(live["version"], self.g["version"] + 1)
        self.assertTrue(live["review"])
        self.assertEqual(len(list(self.backups.iterdir())), 1)
        self.assertTrue((next(self.backups.iterdir()) / housegraph.FILE).exists())


if __name__ == "__main__":
    unittest.main()
