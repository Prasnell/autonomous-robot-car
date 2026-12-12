#!/usr/bin/env python3
"""Unit checks and isolated PTY/world simulations for Stage 8. Voice is off in simulation."""
import argparse
import json
import math
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from robot import findball, housegraph, tofcal, voice
from robot.control import Client, SOCKET_NAME
from sim.sim_world import Box
from test_find import Rig
from tools.check_s8_find import check

CASES = ("ahead", "side", "out_of_range", "absent", "lost", "stop", "teleop_active", "tilted", "tilted_stays",
         "close_edge", "wide50", "beside", "two_balls", "lost_returns", "wiggle_rug", "watch", "corner",
         "wiggle_tight")
# 2026-11-22 (run 20261122-090000-demo):
#   close_edge    the ball 0.9 m out 25 deg left; within about 0.5 m its box nears the picture's bottom edge, where
#                 YOLO keeps it in 1 frame of 3 (p 0.35, conf about 0.42) and the ground and size ranges disagree (4 deg
#                 more pitch, enough at 0.4 m: not level, no range). Docks on the encoders: steering on the sightings without a range,
#                 the measuring point's gap from the ball's track (gap_src track)
#   wide50        the ball 50 deg left of the ahead look: ahead, left and right looks, then it faces the best and docks
#   beside        piano try 3: the ball 0.26 m from the lens 45 deg left, its bottom out of view (size range only)
#   two_balls     console table try 2: two balls (0.55 m 35 deg left, 0.85 m 22 deg left): docks on one, centred
#   lost_returns  the ball gone mid-approach and back once the approach ends lost: the last bearing look sees it and
#                 the approach resumes (piano try 1 ended lost with the ball in that look)
#   wiggle_rug    docked, then the wiggle's TURN ends EVT TIMEOUT (the body turning less than the wheels, as two wheels on
#                 a rug did): still docked, celebration esp32_timeout
# 2026-11-23 (run 20261123-090000-demo):
#   watch         the ball beside the route 0.25 m off the trail, before the viewpoint (the island: in view for 30 s on
#                 the tile while the car drove past it): the drive stops on the steady sighting and docks from there
#   corner        a pillar's corner on the straight line from the viewpoint to the ball (the fireplace: Tier 0 twice):
#                 the ToF sees the line blocked, the car goes round it, faces the ball and docks, no Tier 0
#   wiggle_tight  docked with a box 90 mm beside the car's right front, a map landmark (the room divider: a tyre touched
#                 it in the wiggle, the ToF cannot see beside the car): the wiggle shrinks or is skipped; docked either way


class FindBallTests(unittest.TestCase):
    def test_creep_range_is_from_lens(self):
        raw, cap = findball.creep_targets((0, 0, 0), (2000, 0), 1500)
        self.assertEqual(cap, 330)
        self.assertAlmostEqual(tofcal.correct(raw), 1515, delta=1)
        self.assertEqual(findball.creep_targets((0, 0, 0), (1200, 0), 1500)[1], 0)

    def test_level_check_on_the_2026_11_19_ladders(self):
        # boxes from the ball range ladders: hardwood and flat tile (level), and tile run 1 with the car straddling
        # tile and hardwood (the ground plane read 1665 for 1035)
        from robot.lens import Lens
        from robot.vision import Obj, fuse
        lens = Lens(height_mm=90.0, pitch_deg=2.85)
        sizes, ratio = findball.level_check()
        self.assertEqual((sizes, ratio), ({"sports ball": 78}, 1.3))
        level = {"hardwood 1.0": ([338, 245, 368, 273], 1035), "hardwood 1.5": ([347, 243, 368, 263], 1535),
                 "hardwood 2.0": ([342, 241, 358, 256], 2035), "tile 1.0": ([336, 246, 366, 275], 1035),
                 "tile 1.5": ([333, 244, 354, 265], 1535), "tile 2.0": ([332, 244, 348, 259], 2035)}
        for name, (box, want) in level.items():
            o = fuse(Obj("sports ball", 0.9, box, 0.0), lens, None, 0, sizes, ratio)
            self.assertIs(o.level, True, name)
            self.assertLess(abs(o.dist_mm - want) / want, 0.2, name)
            self.assertLess(abs(o.size_mm - want) / want, 0.1, name)
        tilted = fuse(Obj("sports ball", 0.9, [329, 230, 359, 259], 0.0), lens, {"c": 1700, "t_pi": 0}, 0, sizes,
                      ratio)
        self.assertIs(tilted.level, False)
        self.assertIsNone(tilted.dist_mm)               # neither the ground plane nor the ToF
        self.assertIn("not level", tilted.note)
        untouched = fuse(Obj("sports ball", 0.9, [329, 230, 359, 259], 0.0), lens, None, 0)
        self.assertIsNone(untouched.level)               # without sizes: as before
        self.assertGreater(untouched.dist_mm, 1600)

    def test_ranges_and_choice_from_the_2026_11_22_floor(self):
        """Run 20261122-090000-demo's own detections (detections.jsonl)."""
        from robot.vision import Obj
        # piano try 3: the bottom out of view, the ToF on the chair behind (593); the size range (227) is the ball's
        near = Obj("sports ball", 0.356, (209, 260, 347, 360), 7.5, dist_mm=593, dist_src="tof", size_mm=227)
        self.assertEqual(findball.range_mm(near), 227)
        # not level: no range at all; level: the ground plane
        self.assertIsNone(findball.range_mm(Obj("sports ball", 0.9, (0, 0, 1, 1), 0.0, size_mm=400, level=False)))
        self.assertEqual(findball.range_mm(Obj("sports ball", 0.9, (0, 0, 1, 1), 0.0, ground_mm=376, size_mm=394,
                                               level=True)), 376)
        # a pivot about the rear axle for a near ball is smaller than its bearing in the picture
        self.assertAlmostEqual(findball.axle_turn_deg(12.2, 250), 7.3, delta=0.3)
        self.assertAlmostEqual(findball.axle_turn_deg(10.0, 5000), 9.7, delta=0.2)
        self.assertEqual(findball.axle_turn_deg(10.0, None), 10.0)
        # console table try 2: the yellow ball (0.55 m, 34.6 deg) and the wiffle ball (0.84 m, 22.1 deg) in one look:
        # two balls, the nearer one in more frames wins; its floor position, not the far one's
        pose = (355.0, -778.0, -96.0)
        yellow = [(t, Obj("sports ball", c, (69, 242, 120, 301), 34.6, ground_mm=547, size_mm=539, level=True))
                  for t, c in ((1, 0.92), (2, 0.91), (3, 0.88))]
        white = [(t, Obj("sports ball", 0.8, (158, 242, 193, 279), 22.1, ground_mm=840, size_mm=860, level=True))
                 for t in (1, 2)]
        best = findball.look_best(yellow + white, pose)
        self.assertEqual((best["frames"], best["obj"].bearing_deg), (3, 34.6))
        track = findball.BallTrack()
        self.assertTrue(track.see(pose, best["obj"], best["t"]))
        gap, brg = track.predict(pose, 39, 35)
        self.assertAlmostEqual(gap, 547 - 39 - 35, delta=1)
        self.assertAlmostEqual(brg, 34.6, delta=0.1)
        self.assertAlmostEqual(findball.face_deg(best, pose), findball.axle_turn_deg(34.6, 547), delta=0.1)
        # the search's choice: most frames, then the most confident
        self.assertEqual(findball.best_sighting([{"frames": 2, "conf": 0.9}, {"frames": 5, "conf": 0.4}])["frames"], 5)
        self.assertIsNone(findball.best_sighting([]))

    def test_celebration_phrase_and_chime(self):
        import tempfile
        import wave
        self.assertEqual(voice.phrase_for({"event": "ball_found"}), (voice.FOUND_WORDS, "ball_found", False))
        with tempfile.TemporaryDirectory() as d:
            path = voice.write_chime(Path(d) / "chime.wav")
            with wave.open(str(path)) as w:
                seconds = w.getnframes() / w.getframerate()
                self.assertEqual((w.getnchannels(), w.getsampwidth()), (1, 2))
            self.assertTrue(4.0 < seconds < 6.0, seconds)        # 2026-11-23: about 5 s (the three notes were too short)
        self.assertEqual(list(voice.CHIME_NOTES_HZ), sorted(voice.CHIME_NOTES_HZ))   # rising
        notes = [n for n, _ in voice.TUNE if n is not None]
        top = [max(n) if isinstance(n, tuple) else n for n in notes]
        self.assertEqual(max(top), top[-1])                      # ends on its highest, held chord
        self.assertGreater(voice.TUNE[-1][1], 1.0)

    def test_voice_setting_and_effects(self):
        import tempfile
        import numpy as np
        v = voice.load_voice()
        self.assertTrue(v["model"].name.endswith(".onnx"))
        for name in ("amy", "amy_bright", "robot_ring", "robot_metal"):
            self.assertEqual(voice.load_voice(name)["name"], name)
        with self.assertRaises(ValueError):
            voice.load_voice("no_such_voice")
        rate = 22050
        x = 0.5 * np.sin(2 * np.pi * 200 * np.arange(rate) / rate)
        with tempfile.TemporaryDirectory() as d:
            for name in ("robot_ring", "robot_metal", "amy_bright"):
                f = voice.write_wav(Path(d) / f"{name}.wav", x, rate)
                voice.apply_effects(f, voice.load_voice(name))
                import wave
                with wave.open(str(f)) as w:
                    y = np.frombuffer(w.readframes(w.getnframes()), "<i2") / 32768
                # Piper spoke slower by the pitch factor first: the resample shortens by the same factor
                self.assertAlmostEqual(len(y), rate / voice.length_scale(voice.load_voice(name)), delta=2)
                self.assertAlmostEqual(abs(y).max(), 0.5, delta=0.01)    # the peak kept

    def test_chime_then_words_through_the_speaker(self):
        import queue as q
        import tempfile

        class Clock:
            def ms(self):
                return int(time.monotonic() * 1000)
        with tempfile.TemporaryDirectory() as d:
            spoken = []
            sp = voice.Speaker(Path(d), Clock(), play="off",
                               synth=lambda text, path: spoken.append(text) or Path(path).write_bytes(b"") or 1)
            events = q.Queue()
            sp.start(events)
            events.put({"event": "ball_found", "t_pi": 0})
            time.sleep(1.0)
            sp.close()
            log = (Path(d) / "voice.log").read_text()
            self.assertLess(log.index("event=ball_found_chime"), log.index('text="Found it!"'))
            self.assertEqual(spoken, ["Found it!"])

    def test_spin_setting_removed(self):
        cfg = findball.load()
        self.assertNotIn("celebrate_spin", cfg)
        with patch.object(findball, "CONFIG", Path(__file__).parent / "config/vision.yaml"):
            import tempfile
            text = findball.CONFIG.read_text().replace("  wiggle_deg: 20", "  celebrate_spin: true\n  wiggle_deg: 20")
            with tempfile.NamedTemporaryFile("w", suffix=".yaml") as f:
                f.write(text); f.flush()
                with patch.object(findball, "CONFIG", Path(f.name)), self.assertRaises(ValueError):
                    findball.load()


    def test_quiet_cap_leaves_lower_level_in_place(self):
        with patch.object(voice.subprocess, "run") as amixer:
            amixer.return_value.returncode = 0
            amixer.return_value.stdout = "Simple mixer control 'PCM'\n[6%]"
            self.assertEqual(voice.set_volume("fake", voice.QUIET_VOLUME, cap_only=True), ("PCM", 6))
            self.assertEqual(amixer.call_count, 2)

    def test_floor_checker_fails_missing_setups_and_bad_gap(self):
        row = {"target": "console table", "tyre_gap_mm": 75, "ball_middle_third": True, "heard_chime": True,
               "stopped": True,
               "result": {"found": True, "why": "docked", "dock_gap_mm": 75, "elapsed_ms": 20000, "tier0": 0,
                          "frame": "/runs/x/images/1.jpg", "looks": [{"where": "ahead", "seen": True}],
                          "pivots": [{"command_deg": d, "turned_deg": d} for d in (20, -40, 20)],
                          "total_pivot_deg": 80, "pivot_count": 3, "celebration": "wiggle",
                          "sighting_written": True}}
        self.assertFalse(all(passed for _, passed in check({"runs": [row]})))
        rows = [dict(row, target=name) for name in ("console table", "couch", "island")]
        self.assertTrue(all(passed for _, passed in check({"runs": rows})))
        rows[0]["tyre_gap_mm"] = 110
        self.assertIn(("run 1 console table dock gap", False), check({"runs": rows}))
        rows[0]["tyre_gap_mm"] = 75
        rows[1]["ball_middle_third"] = False
        self.assertIn(("run 2 couch centred", False), check({"runs": rows}))
        rows[1]["ball_middle_third"] = True
        rows[2]["result"] = dict(rows[2]["result"], celebration="spin")
        self.assertIn(("run 3 island celebration", False), check({"runs": rows}))
        for ok in ("wiggle_small", "no_room"):              # 2026-11-23: shrunk or left out for clearance
            rows[2]["result"] = dict(rows[2]["result"], celebration=ok)
            self.assertNotIn(("run 3 island celebration", False), check({"runs": rows}))
        # 2026-11-23: the watch's look first, and two looks after going round something on the line, still pass
        rows[2]["result"] = dict(rows[2]["result"], looks=[
            {"where": w, "seen": True} for w in ("watch", "facing", "after_reposition", "after_reposition")])
        self.assertNotIn(("run 3 island looks", False), check({"runs": rows}))
        # 2026-11-21: frame only (no tape, no chime field), and a not-level look followed by the level creep's look
        frame_only = [{k: v for k, v in dict(r, result=dict(row["result"])).items()
                       if k not in ("tyre_gap_mm", "heard_chime")} for r in rows]
        frame_only[2]["result"]["celebration"] = "wiggle"
        frame_only[0]["result"]["looks"] = [{"where": "ahead", "seen": True, "level": False},
                                            {"where": "left", "seen": False}, {"where": "right", "seen": False},
                                            {"where": "ahead_after_creep", "seen": False},
                                            {"where": "after_level_creep", "seen": True}]
        self.assertTrue(all(passed for _, passed in check({"runs": frame_only})), check({"runs": frame_only}))
        frame_only[0]["result"]["looks"][-1]["seen"] = False         # the last look must see the ball
        self.assertIn(("run 1 console table looks", False), check({"runs": frame_only}))
        frame_only[0]["result"]["looks"][-1]["seen"] = True
        # 2026-11-22: every look first (ahead, left, right), then facing the best: earlier looks may see it
        frame_only[0]["result"]["looks"] = [{"where": w, "seen": w != "right"}
                                            for w in ("ahead", "left", "right", "facing")]
        self.assertTrue(all(passed for _, passed in check({"runs": frame_only})), check({"runs": frame_only}))
        frame_only[0]["result"]["looks"][0]["where"] = "left"            # the search starts ahead
        self.assertIn(("run 1 console table looks", False), check({"runs": frame_only}))
        frame_only[0]["result"]["looks"][0]["where"] = "ahead"
        frame_only[0]["result"]["dock_gap_mm"] = 120
        self.assertIn(("run 1 console table dock gap", False), check({"runs": frame_only}))


def simulate(case, output):
    output.mkdir(parents=True, exist_ok=True)
    target = (4350 if case == "out_of_range" else 3570, 0)
    lens = (2570, 0)                    # the camera at the viewpoint (1 m from the island), facing +x

    def off(dist, deg):
        return lens[0] + dist * math.cos(math.radians(deg)), lens[1] + dist * math.sin(math.radians(deg))
    ball = {"side": (3130, 820), "out_of_range": (4320, 0), "close_edge": off(900, 25), "wide50": off(900, 50),
            "beside": off(260, 45), "two_balls": off(550, 35), "watch": (2300, 250)}.get(case, (3450, 0))
    scene = {} if case == "absent" else {"ball": ("sports ball", *ball)}
    if case == "two_balls":
        scene["ball2"] = ("sports ball", *off(850, 22))
    radius = findball.load()["ball_diameter_mm"] / 2     # the yellow ball's own size, as the level check
    if case.startswith("tilted") or case in ("close_edge", "beside", "two_balls"):
        scene = {k: v + (radius,) for k, v in scene.items()}
    boxes = [Box(4550, 0, width=400, depth=100, height=300)] if case == "out_of_range" else []
    if case == "corner":                # the line y=0 clipped: the pillar spans y -350 to -50
        boxes = [Box(2950, -200, width=300, depth=300, height=600, name="pillar")]
    elif case == "wiggle_tight":        # beside the docked car's right front, clear of the approach: y -260 to -200
        boxes = [Box(3250, -230, width=60, depth=200, height=600, name="divider")]
    start = (0, 0, 0) if case == "watch" else (2000, 0, 0)
    if case not in ("watch", "corner", "wiggle_tight"):
        # the cases before 2026-11-23 test the search at the viewpoint: they start 1.6 m from the island with the
        # ball in view, where the watch would stop them at once (robotd runs in a thread of this process)
        load = findball.load
        unwatch = patch.object(findball, "load", lambda: dict(load(), watch_radius_mm=0))
        unwatch.start()
    else:
        unwatch = None
    rig = Rig(str(output), start, scene, boxes=boxes, max_mm=1500, p_detect=1.0)
    flag = threading.Event()
    worker = None
    try:
        rig.objs.bearing_noise = rig.objs.dist_noise = 0
        if case == "close_edge":
            rig.objs.edge = {"y2_px": 305, "p": 0.35, "conf": 0.42, "tilt_deg": 4.0}
        if case == "beside":
            rig.objs.near_mm = 150.0
        if case == "tilted":            # straddling an edge at the viewpoint, level after the 150 mm creep
            rig.objs.tilt = lambda car: -2.0 if car[0] < 2475 else 0.0
        elif case == "tilted_stays":
            rig.objs.tilt = lambda car: -2.0
        graph = housegraph.empty()
        graph.update(session="stage8-sim",
                     places=[{"id": "start", "pose": [start[0], 0, 0]}, {"id": "end", "pose": [2400, 0, 0]}],
                     landmarks=[{"id": "island", "label": "island", "x_mm": target[0], "y_mm": target[1], "conf": 1}]
                     + ([{"id": "divider", "label": "room divider", "x_mm": 3250, "y_mm": -195, "conf": 1}]
                        if case == "wiggle_tight" else []),
                     edges=[{"kind": "trail", "from": "start", "to": "end"}])
        store = housegraph.Store(rig.state)
        store.write(graph)
        anchored = rig.call("tag_seen", tag_id=0, x_mm=start[0], y_mm=0, theta_deg=0, distance_mm=2000)
        assert anchored["ok"] and anchored["result"]["applied"], anchored
        if case == "teleop_active":
            assert rig.call("teleop_start", owner="stage8test")["ok"]
        elif case in ("stop", "lost", "lost_returns", "wiggle_rug"):
            def intervene():
                gone = None
                while not flag.wait(0.02):
                    if case in ("lost", "lost_returns") and gone is None and rig.truth()[0] >= 2600:
                        gone = rig.objs.objects.pop("ball")
                        if case == "lost":
                            break
                    clog = rig.d.run_dir / "controller.log"
                    if not clog.exists():
                        continue
                    if case == "lost_returns" and gone and "approach_object event=end why=lost" in clog.read_text():
                        rig.objs.objects["ball"] = gone
                        break
                    if case == "wiggle_rug" and "approach_object event=end why=arrived" in clog.read_text():
                        rig.fake.scene.slip = 0.6           # the wheels turn, the body does not: EVT TIMEOUT
                        break
                    if case == "stop" and rig.d.beh and "find_pivots" in rig.d.beh:
                        Client(rig.state / SOCKET_NAME).call("stop", why="stage8test")
                        break
            worker = threading.Thread(target=intervene)
            worker.start()
        reply = rig.call("find_ball", landmark="island")
        outcome = reply.get("result", {})
        sightings = store.load()["ball_sightings"]
        (output / "result.json").write_text(json.dumps({"reply": reply, "sightings": sightings}, indent=2) + "\n")
        print(case, reply.get("error") or outcome.get("why"), "pivot_deg", outcome.get("total_pivot_deg", 0),
              "pivots", outcome.get("pivot_count"), "elapsed_s", round(outcome.get("elapsed_ms", 0) / 1000, 1),
              "looks", outcome.get("looks"), "creep_mm", outcome.get("creep_mm"), "best", outcome.get("best_look"),
              "approach", outcome.get("approach"), "celebration", outcome.get("celebration"), flush=True)
        wire = (rig.d.run_dir / "bridge.log").read_text().splitlines()
        tx = [line for line in wire if " TX " in line]
        clog = (rig.d.run_dir / "controller.log").read_text()
        if case in ("watch", "corner", "wiggle_tight"):
            assert outcome["why"] == "docked" and outcome["found"], reply
            assert 50 <= outcome["dock_gap_mm"] <= 100, reply
            assert outcome["tier0"] == 0, reply
            assert len(sightings) == 1 and math.dist(ball, (sightings[0]["x_mm"], sightings[0]["y_mm"])) < 100, sightings
            g, side = rig.gap_offset(*ball, cls="sports ball")
            print(f"  truth: front tyres {g:.0f} mm from the ball, {side:+.0f} mm off the axis; reported "
                  f"{outcome['dock_gap_mm']}", flush=True)
            assert 40 <= g <= 110 and abs(side) <= 60, (g, side)
            wheres = [look["where"] for look in outcome["looks"]]
            if case == "watch":
                assert outcome.get("diverted") and wheres[0] == "watch", reply
                assert "find_ball event=watch " in clog, "no watch line"
                assert outcome["watch"]["landmark_mm"] <= 2000, outcome["watch"]
                assert outcome["celebration"] == "wiggle", reply
            elif case == "corner":
                assert outcome["repositions"] and "find_ball event=line_blocked " in clog, reply
                assert "after_reposition" in wheres and not outcome["line"]["blocked"], reply
                assert outcome["celebration"] == "wiggle", reply
            else:
                assert outcome["celebration"] in ("wiggle_small", "no_room"), reply
                turns = [p["command_deg"] for p in outcome["pivots"]]
                if outcome["celebration"] == "wiggle_small":
                    w = outcome["wiggle_deg"]
                    assert 0 < w < 20 and turns[-3:] == [w, -2 * w, w], (w, turns)
                else:
                    assert outcome["wiggle_deg"] == 0 and "wiggle_skipped" in clog, reply
        elif case == "teleop_active":
            assert reply.get("error") == "teleop_active", reply
            assert not any(any(f" {cmd} " in line for cmd in ("VEL", "DRIVE", "TURN", "UNTIL")) for line in tx)
        elif case == "stop":
            assert outcome["why"] == "stopped" and outcome["stopped_by"] == "stage8test", reply
            stop_at = max(i for i, line in enumerate(tx[:-1]) if line.endswith(" STOP"))
            assert not any(any(f" {cmd} " in line for cmd in ("VEL", "DRIVE", "TURN", "UNTIL"))
                           for line in tx[stop_at + 1:])
        elif case == "tilted_stays":
            assert outcome["why"] == "not_level" and not outcome["found"], reply
            assert [(look["where"], look.get("level")) for look in outcome["looks"]] == [
                ("ahead", False), ("left", None), ("right", None), ("facing", False), ("after_level_creep", False)], reply
            assert outcome["level_creep_mm"] > 100 and not sightings, reply
            assert not any(" DOCK ON" in line for line in tx), reply
        elif case in ("absent", "lost"):
            assert outcome["why"] == ("not_found" if case == "absent" else "lost"), reply
            assert outcome["found"] is (case == "lost")
            expected = ["ahead", "left", "right"] + (["facing", "last_bearing"] if case == "lost" else [])
            assert [look["where"] for look in outcome["looks"]] == expected, reply
            assert not sightings
        else:
            assert outcome["why"] == "docked" and outcome["found"], reply
            assert 50 <= outcome["dock_gap_mm"] <= 100, reply
            assert outcome["celebration"] == ("esp32_timeout" if case == "wiggle_rug" else "wiggle"), reply
            turns = [p["command_deg"] for p in outcome["pivots"]]
            assert (turns[-1] in (20, -40) if case == "wiggle_rug" else turns[-3:] == [20, -40, 20]) \
                and 360 not in turns, turns
            assert outcome.get("frame") and Path(outcome["frame"]).exists(), outcome.get("frame_error")
            assert outcome["tier0"] == 0, reply
            assert all(" creep" in line for line in tx if " TURN " in line), [l for l in tx if " TURN " in l]
            assert len(sightings) == 1 and outcome["sighting_written"], reply
            balls = [v[1:3] for v in scene.values()] if case == "two_balls" else [ball]
            assert min(math.dist(b, (sightings[0]["x_mm"], sightings[0]["y_mm"])) for b in balls) < 100, sightings
            assert any(" DOCK ON" in line for line in tx), reply
            wheres = [look["where"] for look in outcome["looks"]]
            assert wheres[:3] == ["ahead", "left", "right"], wheres            # every look before choosing
            assert wheres[-1] == {"tilted": "after_level_creep", "lost_returns": "last_bearing"}.get(case, "facing"), wheres
            assert ("ahead_after_creep" in wheres) == (case == "out_of_range"), wheres
            assert outcome["best_look"] == {"side": "left", "out_of_range": "ahead_after_creep", "wide50": "left"}.get(case, outcome["best_look"]), reply
            if case == "tilted":
                assert outcome["looks"][0]["level"] is False and outcome["looks"][0]["seen"], reply
                assert outcome["level_creep_mm"] > 100, reply
            assert (outcome["creep_mm"] > 0) == (case == "out_of_range"), reply
            if case == "ahead":
                assert outcome["pivot_count"] == 6, reply     # left, right, back to face it, the wiggle's three
            if case == "close_edge":
                assert outcome["approach"]["measured"]["gap_src"] == "track", reply
                assert "norange=1" in (rig.d.run_dir / "controller.log").read_text(), "no steering without a range"
            if case == "lost_returns":
                assert outcome["resumed"] == 1 and "last_bearing" in wheres, reply
            # by the truth: front tyres to the nearest ball, and centred on it
            gaps = [rig.gap_offset(*b, cls="sports ball") for b in balls]
            g, side = min((gs for gs in gaps if gs[0] > -50), key=lambda gs: math.hypot(*gs))   # the ball in front
            print(f"  truth: front tyres {g:.0f} mm from the ball, {side:+.0f} mm off the axis; reported "
                  f"{outcome['dock_gap_mm']}", flush=True)
            assert 40 <= g <= 110 and (abs(side) <= 60 or case == "wiggle_rug"), (g, side)
    finally:
        flag.set()
        if worker:
            worker.join()
        rig.close()
        if unwatch:
            unwatch.stop()


if __name__ == "__main__":
    import sys

    if sys.argv[1:2] == ["sim"]:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument("case", choices=(*CASES, "all"))
        parser.add_argument("output", type=Path)
        args = parser.parse_args(sys.argv[2:])
        for case in CASES if args.case == "all" else (args.case,):
            simulate(case, args.output / case)
    else:
        unittest.main()
