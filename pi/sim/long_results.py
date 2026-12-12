"""Long move results for the reason tests (pi/test_mcp.py, pi/tools/test_voice_adapter.sh).

Shaped like the two results of 2026-12-02 whose planner record detail was cut at 2000 characters mid-JSON, so the
voice adapter read reason "error" for runs that arrived: run_e3dd3b6facd9a0ad (go_to_landmark to the pantry door,
11 legs, one path_blocked leg skipped) and run_bd59241da0faa212 (go_home with the trail back, one path_blocked leg).
Both arrived, with no Tier 0. Each result's JSON is well over 2000 characters.
"""

BLOCKED = ("the path passes 131 mm from O2's left edge (x=-3837 y=8438); keep 210 mm (half the car's width + 100) "
           "from every obstacle's edges, and put a waypoint level with the obstacle's near face. Nothing moved")


def _direct(mm):
    return {"arrived": True, "why": "arrived", "mode": "direct", "recovery": False, "distance_driven_mm": mm,
            "tier0": 0, "max_speed_mm_s": 414, "pivots": 0, "searches": 0, "backups": 0, "edge_follows": 0,
            "turn_caps": 0, "pivot_backs": 0}


def _trail(mm):
    return {"arrived": True, "why": "arrived", "frame": "home", "waypoints": 1, "distance_driven_mm": mm,
            "end_error_mm": 48, "elapsed_ms": 4000, "tier0": 0}


def _blocked_then_skipped(mm):
    return [{"arrived": False, "why": "path_blocked", "detail": BLOCKED},
            {"arrived": True, "why": "skipped", "mode": "recovery", "recovery": True, "distance_driven_mm": mm,
             "tier0": 0, "max_speed_mm_s": 413, "pivots": 1, "searches": 0, "backups": 0, "edge_follows": 0,
             "turn_caps": 0, "pivot_backs": 0}]


def go_to_landmark_long():
    """go_to_landmark to a kitchen landmark: 11 legs, leg 8 path_blocked, leg 9 skipped, leg 10 arrived."""
    legs = [_direct(993), _trail(462), _trail(2730), _trail(1545), _direct(1890), _trail(1354), _direct(1503),
            _trail(386)] + _blocked_then_skipped(473) + [_direct(1061)]
    return {"arrived": True, "why": "arrived",
            "landmark": {"id": "lm16", "label": "cabinet", "kind": "fixed", "x_mm": 1200.0, "y_mm": 7300.0,
                         "zone": "z4", "zone_name": "kitchen", "zone_source": "nearest_place", "conf": 0.7,
                         "low_confidence": False, "role": "destination"},
            "picked_by": "id",
            "viewpoint": {"x_mm": 2297.0, "y_mm": 7706.0, "reference": "rear_axle", "method": "direct",
                          "landmark_distance_mm": 1000.0, "axle_distance_mm": 1170.0, "requested_distance_mm": 1000,
                          "beyond_requested": False},
            "legs": legs, "stages": ["trail", "direct"], "graph_version": 12, "route_mm": 13791,
            "trail_route_mm": 17519, "pivots": 11, "pivot_deg": 371, "face_backups": 1, "skipped_points": 1,
            "distance_driven_mm": 12397, "end_pose": [2340.0, 7711.0, -158.0], "bearing_error_deg": 1.83,
            "elapsed_ms": 63253, "max_speed_mm_s": 417, "tier0": 0, "planned_tyre_gap_mm": 830}


def go_home_with_trail_long():
    """go_home from another zone: the trail back (6 legs, leg 2 path_blocked, leg 3 skipped), then the dock."""
    trail_legs = [_direct(1799), _trail(1531)] + _blocked_then_skipped(2234) + [_trail(880), _direct(1190)]
    return {"arrived": True, "why": "arrived", "tag_id": 10, "target": "home", "standoff_mm": 75, "gap_mm": 67,
            "gap_src": "tof", "gap_estimates": {"tof": 67, "odometry": 88}, "elapsed_ms": 5085,
            "max_speed_mm_s": 402, "dock_final": True, "face": True,
            "dock": {"start_gap": 334, "center_mm": 125, "max_mm": 409, "vel_to_ack_ms": 111, "kind": "DONE",
                     "dist": 246, "until_why": "tof", "center": None},
            "route": {"pivots": 0, "searches": 0, "backups": 0, "edge_follows": 0, "tier0": 0, "turn_caps": 0,
                      "pivot_backs": 0, "driven_mm": 189, "max_v": 410, "obstacles": 1},
            "trail": {"arrived": True, "why": "arrived", "legs": trail_legs, "pivots": 7, "pivot_deg": 197,
                      "face_backups": 0, "skipped_points": 1, "distance_driven_mm": 7634, "elapsed_ms": 35799,
                      "tier0": 0, "max_speed_mm_s": 418, "bearing_error_deg": -2.51,
                      "end_pose": [1163.0, 71.0, -174.0]}}
