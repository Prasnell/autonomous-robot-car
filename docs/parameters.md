# Parameters

Every tunable, read from the file that owns it by `pi/tools/list_parameters.py` (generated: do not edit;
change the source, then run the script). Text elsewhere names a setting, never its value.

How a change takes effect: next semantic go_to_landmark (navigation.yaml); next go_home
(go_home.yaml, read at every call); next joystick Start
(teleop.yaml, read at every teleop_start); next Start mapping / Panorama here (mapping.yaml, read at
both and at Finish mapping); restart robotd (the other
Pi config files and robotd's command line, read at start); re-flash (firmware config.h); saved in flash at
once (the ESP32's WHEELS commands); code change (Python module constants, then restart robotd).

## `pi/config/go_home.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `side_margin_mm` | `30` | a lane is clear where nothing is within half_width + this of its centre line; a gap is passable when the car fits with this much each side (push it down to find the limit) | next go_home |
| `decide_mm` | `900` | an obstacle in the lane nearer than this: choose a side and pivot now | next go_home |
| `view_half_deg` | `20` | lanes this far either side of straight ahead count as seen | next go_home |
| `lane_step_deg` | `2` | lanes tried every this many degrees | next go_home |
| `target_mm` | `350` | ToF points this close to the home tag are its wall (or box) itself, never an obstacle | next go_home |
| `zone_spread_deg` | `2.0` | a ToF zone becomes points across +/- this of its centre | next go_home |
| `edge_slack_deg` | `3.0` | a zone on an obstacle's edge (its neighbour reads well past it) only knows the edge is somewhere in the zone: its points get this benefit of the doubt, as an angle seen from the ToF (so more far away, little close in) | next go_home |
| `gap_slack_deg` | `8.0` | the same for anything with obstacles on both sides of the lane (a gap): judged up close, not closed from afar. A zone smears an edge about 0.7 of its 7.5 deg (the 2026-11-01 floor runs) plus zone_spread_deg: about 7.25 deg (6.0 passed the fake only while frames at speed failed to confirm, 2026-11-02) | next go_home |
| `zone_blur_deg` | `3.75` | within the braking zone at the open speed a zone only says an obstacle is somewhere in its 7.5 deg: a point this far outside a lane's edge (as an angle seen from the ToF) counts as in it, so a box at the corridor's edge counts from about 0.9 m at med, not at 0.4 m (run 20261102-090000-demo); it replaces edge_slack_deg there. 0: off | next go_home |
| `near_hold_grids` | `3` | an obstacle counted straight ahead stays counted until this many grids in a row see it out of the way (on and off sightings at speed) | next go_home |
| `open_preset` | `med` | top speed with the corridor clear well ahead: creep, slow, med or fast, never above robotd's --max-speed (demo_up --max-speed) | next go_home |
| `accel_mm_s2` | `400` | speeding up | next go_home |
| `decel_mm_s2` | `120` | the braking zone: down to slow by slow_zone_mm (event=config logs brake_zone) | next go_home |
| `slow_zone_mm` | `500` | at most the slow preset with something in the corridor this close... | next go_home |
| `creep_zone_mm` | `250` | ...creep this close | next go_home |
| `stop_gap_mm` | `150` | nothing in the corridor nearer than this (for the car's own width), or stop | next go_home |
| `squeeze_mm` | `60` | something within half_width + this of the centre line beside or just ahead: creep | next go_home |
| `ramp_down_mm_s2` | `1000` | slowing down for a pivot (never brakes from full speed) | next go_home |
| `hold_deg` | `8` | lanes under this off the heading are steered out while driving, no pivot | next go_home |
| `steer_mm_s_per_deg` | `6` | VEL steering for the heading hold (the body turns moving_turn_factor of it) | next go_home |
| `steer_max_frac` | `0.3` | ...at most this share of the speed | next go_home |
| `moving_turn_factor` | `0.15` | share of the commanded wheel turn the body makes while driving forward (measure it) | next go_home |
| `moving_turns` | `false` | true: gentle turns while moving instead of pivots | next go_home |
| `moving_turn_max_deg` | `30` | ...for direction changes up to this | next go_home |
| `moving_turn_rate_dps` | `30` | ...turning the body at this rate (the wheel difference is capped by steer_max_frac) | next go_home |
| `spin_preset` | `creep` | pivot speed (creep or slow; creep from 2026-11-17, tyre wear) | next go_home |
| `spin_near_preset` | `creep` | ...or this with anything remembered within spin_near_mm of the car | next go_home |
| `spin_near_mm` | `400` |  | next go_home |
| `spin_margin_mm` | `20` | a pivot must keep the car's swept outline this far from every remembered point | next go_home |
| `spin_tof_margin_mm` | `30` | ...and keep them this far beyond Tier 0's threshold in the ToF's view mid-spin; the live ToF (all 8 columns) under the threshold + this: back up first. The threshold mirrors the ESP32's for the TURN (gohome.pivot_tier0_mm: HELLO t0x / slide / t0lat, the measured wheel's start overshoot from wheels.yaml pivot_overshoot_mm_s): set C creep 238 + 30 = 268 | next go_home |
| `near_pivot_tof_mm` | `300` | a pivot starting with the ToF (all 8 columns) under this (leaving a dock): turn toward the | next go_home |
| `near_pivot_side_mm` | `15` | ...side whose columns read farther (l against r, by at least this), when the plan allows | next go_home |
| `near_pivot_extra_deg` | `120` | ...either way: the long way round costs at most this many degrees more (and is <= 270) | next go_home |
| `pivot_extra_deg` | `4` | going round something from a standstill: turn once to the lane plus this, then drive | next go_home |
| `search_step_deg` | `40` | nothing clear in view: pivot this far toward the side kept (else the goal's) and look | next go_home |
| `search_max_deg` | `360` | pivoted this far looking: a dead end | next go_home |
| `back_mm` | `120` | boxed in (cannot pivot): back up this far, once per obstacle (the ESP32 caps it) | next go_home |
| `back_again_mm` | `300` | ...again from the same obstacle once the car has driven this far since its back-up (going round it, not rocking in place) | next go_home |
| `cell_mm` | `30` | one point per cell this size | next go_home |
| `merge_mm` | `150` | points this close belong to the same obstacle | next go_home |
| `memory_travel_mm` | `2000` | a point is forgotten after this much driving since it was last seen... | next go_home |
| `memory_range_mm` | `1500` | ...or further than this from the car... | next go_home |
| `memory_behind_mm` | `400` | ...or more than this behind the rear axle | next go_home |
| `floor_cut_mm` | `25` | a ToF hit lower than this above the floor is the floor, not an obstacle | next go_home |
| `grid_hz` | `5` | ToF grids a second while driving (the TOF line's centre comes every tick) | next go_home |
| `handoff_gap_mm` | `800` | the home tag seen, its gap under this... | next go_home |
| `handoff_bearing_deg` | `6` | ...lined up within this... | next go_home |
| `face_tol_mm` | `150` | ...and the ToF centre not nearer than the camera's gap minus this (or a quarter of it) | next go_home |
| `blind_stop_mm` | `450` | not ready to hand over: stop this far out, line up (at most twice), wait for a sighting | next go_home |
| `tag_wait_s` | `1.5` |  | next go_home |
| `find_step_deg` | `45` |  | next go_home |
| `find_wait_s` | `0.8` | wait this long after each step for a sighting | next go_home |
| `find_max_deg` | `360` |  | next go_home |
| `find_min_step_deg` | `15` | a find_step_deg pivot blocked both ways: try this smaller step either way first | next go_home |
| `find_backs_max` | `2` | then back up (the ESP32 caps it at 150 mm) and look again, at most this often while looking round; dead_end only after that (2026-11-22: it gave up at the couch, 5 mm) | next go_home |
| `no_progress_s` | `45` | no progress_step_mm gained toward home in this long... | next go_home |
| `no_progress_mm` | `2500` | ...or in this much driving: stop, why no_progress | next go_home |
| `progress_step_mm` | `150` |  | next go_home |
| `timeout_s` | `180` | the whole go_home, at most | next go_home |
| `tier0_max` | `2` | Tier 0 stops survived (each is a fresh look, then a pivot or one back-up); one more: stop | next go_home |
| `say_min_s` | `6` | spoken events at most this often (not counting the last one) | next go_home |

## `pi/config/navigation.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `viewpoint_mm` | `1000` | Minimum camera-lens range to the landmark once facing it; an op argument may override it | next semantic go_to_landmark or go_home |
| `high_confidence` | `0.6` | Confidence floor; an explicit low-confidence flag also forces zone-place navigation | next semantic go_to_landmark or go_home |
| `max_join_mm` | `1500` | Maximum off-trail distance to the nearest driven segment, subject to fresh clearance checks | next semantic go_to_landmark or go_home |
| `open_preset` | `med` | Speed on open trail stretches | next semantic go_to_landmark or go_home |
| `near_preset` | `slow` | Speed near kitchen places and the island | next semantic go_to_landmark or go_home |
| `near_island_mm` | `2000` | Slow-region radius around kitchen places and island positions | next semantic go_to_landmark or go_home |
| `arrival_mm` | `100` | Rear-axle viewpoint position tolerance and threshold to skip an already reached trail point | next semantic go_to_landmark or go_home |
| `viewpoint_pass_mm` | `250` | ...the viewpoint also counts as reached when the rear axle goes by it this near (the point behind the axle): set B cannot turn onto a point met a little to the side | next semantic go_to_landmark or go_home |
| `pass_mm` | `300` | A trail point other than the last counts as passed with the rear axle this near (every check is on the rear axle) | next semantic go_to_landmark or go_home |
| `skip_mm` | `700` | ...or, once the rear axle is this near it, when the straight line on to the next point is clear in the ToF memory | next semantic go_to_landmark or go_home |
| `trail_simplify_mm` | `80` | Maximum recorded-point deviation from a simplified trail chord (the trail itself is good to about 200 mm) | next semantic go_to_landmark or go_home |
| `side_join_mm` | `400` | Trails whose centre lines come this close side by side are joined across; 0 turns joins off | next semantic go_to_landmark or go_home |
| `side_join_saving_mm` | `1000` | ...only where the hop saves at least this much trail driving (never a bend's own corner) | next semantic go_to_landmark or go_home |
| `home_trail` | `true` | go_home from another zone than home's, or from too far round: first the trail back to home_viewpoint_mm from tag 10, facing it | next semantic go_to_landmark or go_home |
| `home_direct_max_deg` | `30` | ...too far round: more than this off tag 10's normal (the dock's ToF meets the wall too obliquely past it) | next semantic go_to_landmark or go_home |
| `home_viewpoint_mm` | `1000` | Camera-lens range to tag 10 where that trail return ends and the reactive go_home takes over | next semantic go_to_landmark or go_home |
| `pivot_preset` | `creep` | Every navigation pivot: facing each leg and the final turn to the landmark (creep or slow) | next semantic go_to_landmark or go_home |
| `leg_max_mm` | `3500` | Maximum chord length of one follow_path leg, below its reach and total-length limits | next semantic go_to_landmark or go_home |
| `bearing_tolerance_deg` | `6` | Accepted final bearing error and leg alignment tolerance | next semantic go_to_landmark or go_home |
| `recovery_timeout_s` | `30` | A reactive drive (direct or recovery) that gets no 150 mm nearer its goal for this long stops: no_progress | next semantic go_to_landmark or go_home |
| `lost_route_mm` | `2000` | A reactive drive whose rear axle gets this far to the side of its route (the straight line, or the trail round the point; before its start and past its end only the distance across the line counts) stops: lost_route | next semantic go_to_landmark or go_home |
| `direct` | `true` | Inside a zone drive straight to the target or the next doorway (go_home's reactive avoidance); the trail only between zones | next semantic go_to_landmark or go_home |
| `direct_corridor_mm` | `600` | A direct drive keeps within this either side of its straight line; going round something it leaves only on the side kept, into space the ToF has seen clear | next semantic go_to_landmark or go_home |
| `doorway_trail_mm` | `800` | The trail is kept this far along it either side of a zone change (doorways, the kitchen entry) | next semantic go_to_landmark or go_home |
| `trail_zones` | `[hallway]` | Zones driven on the recorded trail end to end | next semantic go_to_landmark or go_home |
| `landmark_faces` | `[{landmark: island, tag: 13, offset_mm: -270, gap_mm: 200, approach_mm: 1000}]` | A landmark reached at a tagged face, not at its centre (2026-12-07), matched by its reviewed label: offset_mm along the face from the tag (negative: left for the car facing the tag), gap_mm the final front-tyre gap (50 to 500), approach_mm the lens range of the planner's viewpoint V on the face's normal (more than face_settle_mm) | next semantic go_to_landmark |
| `face_settle_mm` | `600` | From V one pivot and a straight DRIVE (near_preset) onto F's line, ending at this lens-to-face range with the tag in view; then square up and the blind ToF finish (DOCK final at creep) | next semantic go_to_landmark or go_home |
| `face_lateral_mm` | `25` | ...where, still, the tag puts the rear axle more than this to the side of F's line: one sidestep (pivot, DRIVE, pivot) before squaring up | next semantic go_to_landmark or go_home |
| `face_sidestep_mm` | `150` | ...driven this far toward the face while it moves across | next semantic go_to_landmark or go_home |
| `face_look_deg` | `20` | Tag not seen at V: look this far each way, then stop at V with face_tag_not_seen | next semantic go_to_landmark or go_home |
| `face_tag_wait_s` | `1.0` | Still window for the tag at V and at the settle stop | next semantic go_to_landmark or go_home |
| `face_square_deg` | `2` | Off square by more than this at the settle stop: one pivot before the DOCK final | next semantic go_to_landmark or go_home |
| `timeout_s` | `300` | Overall navigation deadline, enforced by the shared motion owner | next semantic go_to_landmark or go_home |
| `exclude_terms` | `["ceiling", "laptop", "toy", "knob", "light switch", "charger", "repeater", "vase", "plant", "mat", "rug", "curtain", "pillow", "cushion", "bottle", "remote", "faucet", "range hood", "upper cabinet", "wall art", "wall speaker", "wall panel", "wall clock", "wall decoration", "ceramic pot", "dish rack", "door stop", "picture", "painting", "wall sticker", "speaker", "subwoofer", "stool", "pedestal", "upper kitchen"]` | Case-insensitive label substrings excluding portable, tiny and ceiling objects; large furniture remains eligible | next semantic go_to_landmark or go_home |

## `pi/config/teleop.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `dead_zone` | `0.15` | stick radius (0 to 1) that counts as centred: released or centred stops the car | next joystick Start |
| `drive_cone_deg` | `30` | stick within this of straight up: drive straight ahead, heading held on the gyro | next joystick Start |
| `back_cone_deg` | `45` | stick within this of straight down and pulled past back_push: one back-up per pull | next joystick Start |
| `back_push` | `0.6` | ...everything else outside the dead zone (sideways, the diagonals) pivots, by the sign of x | next joystick Start |
| `speed_default` | `slow` | the page's selector at Start | next joystick Start |
| `pivot_max_mm_s` | `200` | wheel speed of a pivot at a full sideways push (never above the speed chosen); a light push pivots at creep | next joystick Start |
| `wheel_slew_mm_s2` | `1200` | each wheel's command changes at most this fast (drive to pivot, speeding up); stops are never ramped | next joystick Start |
| `steer_mm_s_per_deg` | `6` | wheel difference per degree off the held heading | next joystick Start |
| `steer_max_frac` | `0.3` | ...at most this share of the speed | next joystick Start |
| `trim_rate_dps` | `20` | sideways input inside the drive cone moves the held heading this fast at the cone's edge... | next joystick Start |
| `trim_lead_deg` | `10` | ...but never more than this ahead of where the car points (the car follows only slowly) | next joystick Start |
| `back_mm` | `100` | one DRIVE backward per pull; release and pull again for another. At most the cap | next joystick Start |
| `back_preset` | `creep` | creep or slow | next joystick Start |
| `release_stop` | `brake` | what release, centre and the dead-man send: brake (active brake, shortest stop) or stop | next joystick Start |
| `deadman_ms` | `300` | no stick update for this long: the car stops (Wi-Fi gone, phone locked, page closed) | next joystick Start |
| `idle_end_s` | `60` | no stick update for this long: the teleop session ends (the page is gone) | next joystick Start |
| `tick_ms` | `50` | robotd's teleop loop: dead-man check, slew, VEL when it changes (robotd TELEOP_VEL_REPEAT_MS) | next joystick Start |
| `vel_ms` | `300` | each VEL's duration: if robotd itself stalls, the ESP32 stops the car after this | next joystick Start |
| `log_idle_every` | `10` | controller.log: a tick line every tick while moving, every this many while stopped | next joystick Start |

## `pi/config/mapping.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `trail_hz` | `10` | pose rows a second (robotd asks STATUS when the newest ST is older than one period) | next Start mapping, Panorama here, Finish or map_session.py run |
| `frame_hz` | `2` | driving frames saved a second, full size, with the pose (stage 12, debugging) | next Start mapping, Panorama here, Finish or map_session.py run |
| `frame_quality` | `85` | JPEG quality of driving and panorama frames | next Start mapping, Panorama here, Finish or map_session.py run |
| `wifi_hz` | `1` | the Pi's Wi-Fi signal rows a second, with the pose and the page's round trip | next Start mapping, Panorama here, Finish or map_session.py run |
| `pano_step_deg` | `60` | six headings: 0, step, 2 x step ... in the home frame when anchored, from the start else | next Start mapping, Panorama here, Finish or map_session.py run |
| `pivot_preset` | `slow` | each pivot is one TURN ended on the gyro: creep or slow | next Start mapping, Panorama here, Finish or map_session.py run |
| `retry_deg` | `3` | reached heading further than this from the target: one more small TURN... | next Start mapping, Panorama here, Finish or map_session.py run |
| `max_retries` | `1` | ...at most this many per heading | next Start mapping, Panorama here, Finish or map_session.py run |
| `settle_ms` | `300` | still this long after the pivot's EVT before the frame (robotd CAPTURE_SETTLE_MS is the floor: the frame is never older than that after the motion ended) | next Start mapping, Panorama here, Finish or map_session.py run |
| `frame_wait_ms` | `1500` | how long to wait for such a frame and a fresh ST; none: the panorama is cancelled | next Start mapping, Panorama here, Finish or map_session.py run |
| `link_lost_ms` | `1500` | no stick update for this long during a panorama: it is cancelled and the car stops (a panorama is pivots in place, so it tolerates more than teleop.yaml deadman_ms) | next Start mapping, Panorama here, Finish or map_session.py run |
| `thumb_width` | `160` | the page's thumbnail strip | next Start mapping, Panorama here, Finish or map_session.py run |
| `sigma0_mm` | `20` |  | next Start mapping, Panorama here, Finish or map_session.py run |
| `tag_err_frac` | `0.04` | distance and bearing error, and the car heading's swing, per mm of camera-to-tag distance | next Start mapping, Panorama here, Finish or map_session.py run |
| `drift_frac` | `0.02` | dead reckoning error per mm driven since the last home fix | next Start mapping, Panorama here, Finish or map_session.py run |
| `drift_mm_s` | `2` | ...and per second since it (gyro drift, wheel slip on pivots) | next Start mapping, Panorama here, Finish or map_session.py run |
| `max_dist_mm` | `3500` | sightings further than this are not used | next Start mapping, Panorama here, Finish or map_session.py run |
| `heading_max_dist_mm` | `2000` | the face heading uses only sightings this near (the tag's own angle; robot/posefilter.py trusts it only within about 2 m for these tags) | next Start mapping, Panorama here, Finish or map_session.py run |
| `outlier_k` | `3.0` | a sighting further than this x the median distance from the first estimate is dropped | next Start mapping, Panorama here, Finish or map_session.py run |
| `outlier_min_mm` | `150` | ...but never one within this | next Start mapping, Panorama here, Finish or map_session.py run |
| `need_anchored` | `true` | use only sightings taken while the heading was anchored to the home tag | next Start mapping, Panorama here, Finish or map_session.py run |
| `visit_gap_s` | `10` |  | next Start mapping, Panorama here, Finish or map_session.py run |
| `loop_min_mm` | `3000` | the car drove at least this far between the first and the last visit | next Start mapping, Panorama here, Finish or map_session.py run |
| `loop_n` | `10` | median over the first this many sightings of the last visit... | next Start mapping, Panorama here, Finish or map_session.py run |
| `loop_max_dist_mm` | `2500` | ...within this distance of the tag | next Start mapping, Panorama here, Finish or map_session.py run |
| `edge_step_mm` | `100` | the polyline between two places keeps a point every this far | next Start mapping, Panorama here, Finish or map_session.py run |
| `image_px_per_m` | `80` | map.png scale | next Start mapping, Panorama here, Finish or map_session.py run |
| `wifi_weak_dbm` | `-75` | map.png colour ramp from this (lightest)... | next Start mapping, Panorama here, Finish or map_session.py run |
| `wifi_strong_dbm` | `-45` | ...to this (darkest) | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_kf_step_mm` | `500` | a keyframe every this far driven... | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_kf_turn_deg` | `45` | ...every this far turned, and where a pivot starts and ends, and at every place | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_along_frac` | `0.02` | odometry between keyframes: sigma along the car's axis, a share of the distance driven | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_lat_frac` | `0.03` | ...sideways, a share of the distance | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_deg_per_m` | `0.5` | ...heading, degrees per metre driven... | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_turn_frac` | `0.01` | ...plus this share of the rotation (pivots and panoramas cost more heading)... | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_deg_per_min` | `0.3` | ...plus this much a minute (gyro drift while standing) | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_dist_frac` | `0.03` | a tag sighting's distance: sigma this share of the distance... | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_dist_mm` | `20` | ...and this much | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_brg_deg` | `1.0` | its bearing: sigma (degrees). Distance and bearing are used at any range | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_theta_deg_per_m` | `1.5` | the tag's own angle: sigma this many degrees a metre (at least 1), used only within robot/posefilter.py anchor_max_mm for the tag's size, as the pose filter trusts it | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_group_cap` | `5` | sightings of one tag from one keyframe count at most this many times between them | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_cauchy` | `2.5` | robust loss: a sighting this many sigmas off already counts half | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_face_prior_deg` | `90` | an anchor's facing before any near sighting: toward where it was seen from, this loose | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_cam_yaw` | `false` | also solve a camera yaw (reported only: never applied to the rays; map_session.py camyaw) | next Start mapping, Panorama here, Finish or map_session.py run |
| `pg_cam_yaw_prior_deg` | `3` | ...held to 0 this loosely | next Start mapping, Panorama here, Finish or map_session.py run |
| `overlap_mm` | `600` |  | next Start mapping, Panorama here, Finish or map_session.py run |
| `overlap_gap_s` | `60` |  | next Start mapping, Panorama here, Finish or map_session.py run |

## `pi/config/labeling.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `model` | `gemini-robotics-er-2-preview` |  | next label_session.py run or rebuild |
| `endpoint` | `interactions` | interactions or generateContent; fixed Gemini host. | next label_session.py run or rebuild |
| `thinking_field` | `generation_config.thinking_level` | Dotted request field; generateContent uses generationConfig.thinkingConfig.thinkingLevel. | next label_session.py run or rebuild |
| `thinking_level` | `medium` |  | next label_session.py run or rebuild |
| `wheel_set` | `B` | Recorded session wheel set; sets the prompt height without contacting hardware. | next label_session.py run or rebuild |
| `timeout_s` | `90` |  | next label_session.py run or rebuild |
| `attempts` | `3` |  | next label_session.py run or rebuild |
| `backoff_s` | `2` |  | next label_session.py run or rebuild |
| `max_output_tokens` | `8192` |  | next label_session.py run or rebuild |
| `single_range_mm` | `2500` | Prior only: object points are not floor contact points. | next label_session.py run or rebuild |
| `single_uncertainty_mm` | `2500` |  | next label_session.py run or rebuild |
| `bearing_sigma_deg` | `3` | Assumed VLM pointing error, not calibrated. | next label_session.py run or rebuild |
| `pose_sigma_mm` | `200` | Conservative floor for corrected pose uncertainty. | next label_session.py run or rebuild |
| `min_baseline_mm` | `300` |  | next label_session.py run or rebuild |
| `min_crossing_deg` | `10` |  | next label_session.py run or rebuild |
| `max_range_mm` | `15000` |  | next label_session.py run or rebuild |
| `association_mm` | `700` | Ray residual gate for same-label instance association. | next label_session.py run or rebuild |
| `merge_mm` | `1000` | Maximum separation of same-group hypotheses; source points are retained. | next label_session.py run or rebuild |
| `room_min_share` | `0.6666666667` | Share of all expected frames, including failed ones. | next label_session.py run or rebuild |
| `estimated_input_tokens` | `1200` | Planning estimate per image and prompt, not a billing guarantee. | next label_session.py run or rebuild |
| `estimated_output_tokens` | `2000` | Includes thinking; actual usage is reported separately. | next label_session.py run or rebuild |
| `input_usd_per_million` | `1.00` | Preview pricing checked 2026-11-14; verify before the real run. | next label_session.py run or rebuild |
| `output_usd_per_million` | `5.00` |  | next label_session.py run or rebuild |
| `synonyms.sofa` | `couch` |  | next label_session.py run or rebuild |
| `synonyms.sofas` | `couch` |  | next label_session.py run or rebuild |
| `synonyms.couches` | `couch` |  | next label_session.py run or rebuild |
| `synonyms.fridges` | `refrigerator` |  | next label_session.py run or rebuild |
| `synonyms.fridge` | `refrigerator` |  | next label_session.py run or rebuild |
| `synonyms.refrigerators` | `refrigerator` |  | next label_session.py run or rebuild |
| `synonyms.kitchen island` | `island` |  | next label_session.py run or rebuild |
| `synonyms.islands` | `island` |  | next label_session.py run or rebuild |
| `synonyms.digital pianos` | `digital piano` |  | next label_session.py run or rebuild |
| `synonyms.coffee tables` | `coffee table` |  | next label_session.py run or rebuild |
| `synonyms.dining tables` | `dining table` |  | next label_session.py run or rebuild |
| `synonyms.staircase` | `stairs` |  | next label_session.py run or rebuild |
| `synonyms.stairway` | `stairs` |  | next label_session.py run or rebuild |
| `synonyms.chairs` | `chair` |  | next label_session.py run or rebuild |
| `synonyms.stools` | `stool` |  | next label_session.py run or rebuild |
| `synonyms.windows` | `window` |  | next label_session.py run or rebuild |
| `synonyms.doors` | `door` |  | next label_session.py run or rebuild |
| `merge_groups.couch` | `[couch, sofa, sectional sofa, leather sofa]` |  | next label_session.py run or rebuild |
| `merge_groups.curtain` | `[curtain, curtains]` |  | next label_session.py run or rebuild |
| `merge_groups.wall art` | `[picture frame, framed picture, wall art]` |  | next label_session.py run or rebuild |
| `merge_groups.island` | `[island, kitchen island]` |  | next label_session.py run or rebuild |
| `merge_groups.refrigerator` | `[refrigerator, fridge]` |  | next label_session.py run or rebuild |
| `merge_groups.room divider` | `[room divider, decorative screen, decorative partition wall, room divider screen, partition wall]` |  | next label_session.py run or rebuild |
| `merge_groups.console table` | `[console table, glass console table]` |  | next label_session.py run or rebuild |
| `merge_groups.stairs` | `[stairs, stair railing, bannister, staircase]` |  | next label_session.py run or rebuild |
| `merge_groups.window shutter` | `[window shutter, window shutters, window with shutters]` |  | next label_session.py run or rebuild |
| `merge_groups.recliner` | `[recliner, recliner chair]` |  | next label_session.py run or rebuild |
| `ignore_labels` | `[electrical outlet, wall outlet, power outlet, thermostat, shoes, dish towel, door stopper, wall mounted hook, paper towel holder, pillow, basket, computer tower]` |  | next label_session.py run or rebuild |
| `zone_cues.living room` | `[digital piano, coffee table, console table]` |  | next label_session.py run or rebuild |
| `zone_cues.hallway` | `[stairs, room divider]` |  | next label_session.py run or rebuild |
| `zone_cues.family area` | `[television, fireplace, recliner, couch, curtain]` |  | next label_session.py run or rebuild |
| `zone_cues.kitchen` | `[island, refrigerator, dining table]` |  | next label_session.py run or rebuild |
| `zones.parent` | `family area` |  | next label_session.py run or rebuild |

## `pi/config/map_video.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `width` | `1920` |  | next render_map_video.py |
| `height` | `1080` |  | next render_map_video.py |
| `background` | `'#111418'` |  | next render_map_video.py |
| `margin_px` | `72` |  | next render_map_video.py |
| `rotate_clockwise` | `true` | Put the long house axis across the landscape frame. | next render_map_video.py |
| `zone_padding_mm` | `1000` |  | next render_map_video.py |
| `zone_alpha` | `46` |  | next render_map_video.py |
| `zone_font_px` | `34` |  | next render_map_video.py |
| `landmark_font_px` | `25` |  | next render_map_video.py |
| `secondary_font_px` | `16` | Every retained landmark outside the primary selection, including low confidence. | next render_map_video.py |
| `zone_colors.living room` | `'#65a9ec'` |  | next render_map_video.py |
| `zone_colors.hallway` | `'#b795eb'` |  | next render_map_video.py |
| `zone_colors.family area` | `'#5bc79c'` |  | next render_map_video.py |
| `zone_colors.dining area` | `'#ec88b9'` |  | next render_map_video.py |
| `zone_colors.kitchen` | `'#efb668'` |  | next render_map_video.py |
| `landmarks.aliases` | `[digital piano]` |  | next render_map_video.py |
| `landmarks.aliases` | `[couch, sofa, sectional sofa, leather sofa]` |  | next render_map_video.py |
| `landmarks.zone` | `living room` |  | next render_map_video.py |
| `landmarks.aliases` | `[coffee table]` |  | next render_map_video.py |
| `landmarks.aliases` | `[console table, glass console table]` |  | next render_map_video.py |
| `landmarks.aliases` | `[stairs, staircase, stairway]` |  | next render_map_video.py |
| `landmarks.aliases` | `[fireplace]` |  | next render_map_video.py |
| `landmarks.aliases` | `[television, tv]` |  | next render_map_video.py |
| `landmarks.aliases` | `[sectional, sectional sofa, couch, sofa]` |  | next render_map_video.py |
| `landmarks.zone` | `family area` |  | next render_map_video.py |
| `landmarks.aliases` | `[recliner, recliner chair]` |  | next render_map_video.py |
| `landmarks.aliases` | `[dining table]` |  | next render_map_video.py |
| `landmarks.aliases` | `[island, kitchen island]` |  | next render_map_video.py |
| `landmarks.aliases` | `[refrigerator, fridge]` |  | next render_map_video.py |

## `pi/config/label_zones.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `sessions.20260101-090000.places.p01` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p02` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p03` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p04` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p05` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p06` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p07` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p08` | `hallway` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p09` | `hallway` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p10` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p11` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p12` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p13` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p14` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p15` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p16` | `kitchen` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p17` | `hallway` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p18` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p19` | `living room` |  | next label_session.py run or rebuild |
| `sessions.20260101-090000.places.p20` | `living room` |  | next label_session.py run or rebuild |

## `pi/config/car.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `length_mm` | `238` | front tyres (front-most point) to the rear-most point. Measured 2026-10-24 | restart robotd |
| `width_mm` | `220` | outside of the left tyres to outside of the right tyres, the widest point. Measured 2026-10-31, after the washers (225 on 2026-10-24, before them) | restart robotd |
| `track_mm` | `192.5` | centre of the left tyres' tread to the centre of the right ones. Measured 2026-10-31, after the washers | restart robotd |
| `wheelbase_mm` | `172.5` | front axle to rear axle. Measured 2026-10-24 | restart robotd |
| `body_box_mm` | `[215, 155]` | the grey chassis box, length x width, without the wheels | restart robotd |
| `tof_side_mm` | `0` | ToF centre left of the car's centre line (negative: right) | restart robotd |
| `tape_points_mm.side` | `215` |  | restart robotd |
| `tape_points_mm.front` | `160` |  | restart robotd |
| `tape_points_mm.rear` | `160` |  | restart robotd |

## `pi/config/wheels.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `base_set` | `A` | the heights below were measured on this set (stage 03) | restart robotd |
| `camera_height_mm` | `87.0` | lens centre above the floor on the base set (docs/measurements.md, stage 03) | restart robotd |
| `camera_pitch_deg` | `2.85` | the camera's view axis points this far ABOVE level (positive = up). Not wheel-set dependent. Measured 2026-10-31 from tag 10's centre height (280 mm) in runs 20261031-090400/205402/210358/210434/210539 at 1.63 and 3.1 m: 2.85 +/- 0.2 deg (docs/measurements.md, camera pitch). By eye the mount looks level: a mount or optical centre offset; robot/lens.py turns every ray by it (ground plane, bearings, tags) | restart robotd |
| `tof_height_mm` | `120.0` | ToF centre above the floor on the base set | restart robotd |
| `tof_ahead_mm` | `155.0` | ToF front face ahead of the rear axle (the pose point): the chassis, every set. 205 - 50, measured 2026-10-24 (front tyres 205 ahead of the rear axle, ToF face 50 behind them) | restart robotd |
| `tof_setback_mm` | `50` | front tyres (the front-most point) ahead of the ToF face, sets A and B (2026-10-24). The front-most point is tof_ahead_mm + this: 205 on A and B | restart robotd |
| `pivot_overshoot_mm_s` | `0` | the measured forward wheel over the preset at a pivot's start, sets that give none (A and B: set B's creep pivots fired Tier 0 at t0 174 to 175, inside the 20% drift correction). The ESP32's Tier 0 uses the measured speed when larger: gohome.pivot_tier0_mm mirrors it | restart robotd |
| `half_track_mm` | `175` | effective half-track that turns wheel speeds into a body turn rate, sets A and B (set A's yaw calibration; skid-steer tyres slip, so it is wider than half the 192.5 track) | restart robotd |
| `sets.A.diameter_mm` | `67.5` | hard wheels, tape removed. Measured: not yet | restart robotd |
| `sets.B.diameter_mm` | `73.5` | 75 mm soft rubber, foam-stuffed: 3 mm higher than A. Measured 2026-10-30 loaded, foam in: axle height x 2 (ground clearance 1.2 cm); ticks/mm by tape 2.09 on 2026-10-30 (2.10 for 73.5), 2.062 on 2026-10-31 after the washers (2678 ticks over 1298 mm; saved, WHEELS CAL B 2.062) | restart robotd |
| `sets.C.diameter_mm` | `90.0` | REV DUO 90 mm, omni on the front, traction on the rear (the encoders). Fitted and measured loaded on the floor 2026-12-04. Firmware fw 2.4.5: WHEELS C, seeded at 1.684 ticks/mm (set B's 2.062 x 73.5 / 90, config.h WHEEL_C_TPM_SEED), uncalibrated until the wheel trial | restart robotd |
| `sets.C.camera_height_mm` | `96.0` | driving camera lens centre above the floor, measured 2026-12-04 (the radius rule gives 98.25) | restart robotd |
| `sets.C.tof_height_mm` | `132.0` | ToF window centre above the floor, measured 2026-12-04 (the radius rule gives 131.25) | restart robotd |
| `sets.C.tof_setback_mm` | `59` | the ToF face behind the front-most point: 59 by tape on 2026-12-05 (57 on 2026-12-04; B 50). Every gap to the tyres, the dock aim (75 + this) and s06_floor's Tier 0 limit use it. The firmware's Tier 0 extra for set C is this less set B's 50 (config.h WHEEL_T0_EXTRA_C_MM 9, fw 2.4.6): change both together | restart robotd |
| `sets.C.front_mm` | `212` | rear axle to the front-most point, by tape 2026-12-05 (the ToF face 155 + 59 would say 214: the two tape readings disagree by 2 mm; the measured one is used). Lens 42 behind it | restart robotd |
| `sets.C.length_mm` | `260` | front-most to rear-most point including the wheels, 2026-12-05 (s06_floor f_setup shows it). The Pi's outline on this set (robot/car.py, read at use time): path checks, corridors, pivot sweeps and clearance; the rear-most point is this less front_mm, 48 behind the axle | restart robotd |
| `sets.C.width_mm` | `215` | widest point including the wheels, 2026-12-05 (as length_mm) | restart robotd |
| `sets.C.wheelbase_mm` | `170` | front axle to rear axle by tape, 2026-12-05 (car.yaml's 172.5 is set B's) | restart robotd |
| `sets.C.pivot_ahead_mm` | `0` | a pivot in place turns about this point ahead of the rear axle: the omni fronts slide, the rear axle stays put (sets A and B: half the wheelbase). robot/car.py pivot_clear_mm (117 here, B 159), go_home's pivot sweep and lanes; docs/wheel_set_c.md, pivot point | restart robotd |
| `sets.C.moving_turn_factor` | `0.40` | share of the wheel-speed turn the body makes with both wheels going forward: the omni fronts slide sideways. ARC 500 -90 slow (run 20261205-090100-s06floor): 51 deg on the gyro for 130 deg of encoder yaw, 0.39 (the tape said 56, 0.43). follow_path steers on the half-track / this; the firmware's ARC uses the same number (config.h WHEEL_MOVE_TURN_C). Measure: docs/wheel_set_c.md, moving-turn factor | restart robotd |
| `sets.C.rear_track_mm` | `200.0` | rear tyre centre to centre (185 between the inner faces, tyres 15 wide), 2026-12-04. The firmware's yaw estimate for C uses it (config.h WHEEL_C_HALF_TRACK_MM); WHEELS YAW C overrides | restart robotd |
| `sets.C.pivot_overshoot_mm_s` | `120` | creep TURNs on set C: ST vl / vr's forward wheel 110 median, 231 at p95, 315 once (77 samples, runs 2026-12-04 to 07); run 20261207-090000-demo fired Tier 0 at t0=237, a measured 248. 130 + 120 = 250 gives the Pi t0 238 (gohome.pivot_tier0_mm) | restart robotd |
| `sets.C.half_track_mm` | `100.0` | omni fronts: the body pivots about the rear axle, so half the rear track. Replace with the wheel trial's measured value (check_trial.py prints it: tpd / tpm x 180 / pi) | restart robotd |

## `pi/config/tof_correction.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `measured` | `true` |  | restart robotd |
| `k` | `1.08787` |  | restart robotd |
| `b` | `-19.8` |  | restart robotd |
| `run` | `20261031-090000-tofscale` |  | restart robotd |
| `date` | `'2026-10-31'` |  | restart robotd |
| `worst_residual_mm` | `4.7` |  | restart robotd |

## `pi/config/tags.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `family` | `tag36h11` |  | restart robotd |
| `in_use` | `full` |  | restart robotd |
| `decode_px_per_cell` | `8` |  | restart robotd |

## `pi/config/pose_filter.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `live_anchors` | `false` | true: the anchors correct the pose live; false: logged and recorded only | restart robotd |
| `anchor_max_turn_deg` | `10` | the heading change it asks for at once | restart robotd |
| `anchor_max_jump_mm` | `300` | the position change it asks for at once | restart robotd |
| `anchor_max_disagree_mm` | `500` | the sighting's disagreement with the pose (moving corrections are capped per sighting, so this is what stops a slow drag: tag 11 asked for 2000 mm on 2026-11-13) | restart robotd |
| `lift_watch` | `true` | false: no lift watch at all | restart robotd |
| `lift_quiet_ms` | `1500` | armed only this long after the last command or behaviour ended (coast and slide) | restart robotd |
| `lift_gyro_ms` | `500` | gyro above STILL_GZ_DEG_S in ST lines spanning this long (two ST in a row at least) | restart robotd |
| `lift_enc_ticks` | `20` | a rear count this far from where the car stood (set C 1.71 ticks/mm: about 12 mm) | restart robotd |
| `lift_tof_jump_mm` | `300` | the ToF centre this far from its median of the second before, with the gyro moving | restart robotd |
| `lift_status_ms` | `250` | an ST this often (not every second) while a lift is suspected or the car is up | restart robotd |
| `set_down_ms` | `1500` | still this long (gyro, wheel speeds 0, counts within set_down_enc_ticks): set_down | restart robotd |
| `set_down_enc_ticks` | `3` | a still ST: each rear count within this of the ST before | restart robotd |
| `look_round_steps` | `8` | stops, the first one where the car stands | restart robotd |
| `look_round_step_deg` | `45` | the pivot between stops | restart robotd |
| `look_round_wait_s` | `3.0` | the longest wait at a stop (an ST, then five sightings at about 5 Hz) | restart robotd |
| `look_round_preset` | `creep` | creep or slow | restart robotd |
| `look_round_backs_max` | `2` | back-ups to clear a pivot (each at most 150 mm, the ESP32's cap), in the whole look | restart robotd |

## `pi/config/vision.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `model` | `yolo26s_384x640_ncnn_model` | folder in ~/models/yolo, or an absolute path | restart robotd; find_ball settings at next request |
| `imgsz` | `[384, 640]` | the export's input, height and width | restart robotd; find_ball settings at next request |
| `conf_min` | `0.35` | boxes below this are dropped before anything sees them | restart robotd; find_ball settings at next request |
| `find_ball.look_deg` | `40` | Side looks relative to the arrival heading | restart robotd; find_ball settings at next request |
| `find_ball.detect_range_mm` | `1500` | Trusted lens range, set from the ball range ladder | restart robotd; find_ball settings at next request |
| `find_ball.ball_diameter_mm` | `78` | the yellow ball, from its pixel width on the 2026-11-19 hardwood ladder (1.0 to 2.5 m) | restart robotd; find_ball settings at next request |
| `find_ball.level_ratio` | `1.3` | ball range trusted only while ground plane / size range is within 1/1.3 to 1.3 (level: 0.85 to 0.96 on 2026-11-19; straddling tile and hardwood: 1.50 to 1.53) | restart robotd; find_ball settings at next request |
| `find_ball.level_creep_mm` | `150` | not level at the look: creep this far ahead once and look again, else stop not_level | restart robotd; find_ball settings at next request |
| `find_ball.look_s` | `1.0` | Time to wait for a fresh detection at each heading | restart robotd; find_ball settings at next request |
| `find_ball.dock_tol_mm` | `25` | docked only within this of approach_object's standoff (robotd APPROACH_STANDOFF_MM) | restart robotd; find_ball settings at next request |
| `find_ball.wiggle_deg` | `20` | The celebration: this far each way about the docking heading, at navigation's pivot_preset | restart robotd; find_ball settings at next request |
| `find_ball.wiggle_min_deg` | `8` | ...a sweep the ToF or a landmark near the car does not clear shrinks to half, then this, else no wiggle | restart robotd; find_ball settings at next request |
| `find_ball.wiggle_landmark_mm` | `600` | ...map landmarks (kept, positioned) this near the rear axle count as things beside the car | restart robotd; find_ball settings at next request |
| `find_ball.wiggle_margin_mm` | `60` | ...and the sweep keeps the car's outline this far from them and from the ToF's hits (rough points) | restart robotd; find_ball settings at next request |
| `find_ball.watch_radius_mm` | `2000` | On the way: a steady ball sighting with the car in the landmark's zone or this near it stops the drive and searches there | restart robotd; find_ball settings at next request |
| `find_ball.watch_frames` | `3` | ...steady: this many frames with the ball in watch_window_s | restart robotd; find_ball settings at next request |
| `find_ball.watch_window_s` | `1.0` | ...the window those frames must fall in | restart robotd; find_ball settings at next request |
| `find_ball.watch_conf` | `0.5` | ...each at least this confident and, with a range, within detect_range_mm | restart robotd; find_ball settings at next request |
| `find_ball.line_block_tol_mm` | `150` | Before the approach: a ToF hit in the car's corridor this much nearer than the ball blocks the line | restart robotd; find_ball settings at next request |
| `find_ball.reposition_gap_mm` | `450` | Line blocked: go round it (go_home's avoidance) until the front tyres are this near the ball, then face it and approach as before | restart robotd; find_ball settings at next request |
| `find_ball.reposition_max` | `2` | ...at most this many times; then the approach as before (Tier 0 is the backstop) | restart robotd; find_ball settings at next request |

## `pi/config/voice.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `voice` | `northern_english_male` | the one robotd speaks with: a name from voices below | restart robotd |
| `voices.northern_english_male` | `{model: en_GB-northern_english_male-medium.onnx}` | the voice since stage 09 (hard to follow across a room over the motors, 2026-11-23) | restart robotd |
| `voices.amy` | `{model: en_US-amy-medium.onnx}` | sample 1: clearer, higher | restart robotd |
| `voices.amy_bright` | `{model: en_US-amy-medium.onnx, pitch_semitones: 1.5}` | sample 2: amy pitched up a little | restart robotd |
| `voices.robot_ring` | `{model: en_US-amy-medium.onnx, pitch_semitones: 2.0, ring_hz: 45, ring_mix: 0.3}` | sample 3 | restart robotd |
| `voices.robot_metal` | `{model: en_US-amy-medium.onnx, pitch_semitones: 2.0, metal_ms: 5, metal_feedback: 0.35, ring_hz: 80, ring_mix: 0.15}` | sample 4 | restart robotd |
| `voices.lessac` | `{model: en_US-lessac-medium.onnx}` | extra: the other clear en_US voice | restart robotd |

## `pi/config/landmark_review.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `http_port` | `8093` | Laptop browser: http://<pi>.local:8093 (the joystick page is 8092) | restart landmark_review.py |
| `key_terms` | `[couch, sofa, island, fireplace, piano, console table, side table, coffee table, room divider, bookshelf,` |  | restart landmark_review.py |
| `far_sighting_mm` | `5000` | Flag a kept landmark's sighting from a place in another zone further away than this (2026-11-23: a cabinet's sighting from the living room was of the room divider, 6.6 m) | restart landmark_review.py |
| `ray_disagree_mm` | `600` | ...or whose ray passes further than this from the landmark's position (stage 6 associates rays within 700) | restart landmark_review.py |

## `pi/config/exit_criteria.yaml`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `s05.soak_minutes` | `10` | the soak must run at least this long | next checker run |
| `s05.ack_max_ms` | `50` | protocol.md: ACK within 50 ms. Measured on the Pi, TX line to RX line | next checker run |
| `s05.reply_timeout_ms` | `500` | no ACK or REJ by then counts as unanswered | next checker run |
| `s05.tof_period_ms` | `100` | TOF line every 100 ms in REMOTE (firmware checks every 20 ms) | next checker run |
| `s05.tof_gap_max_ms` | `180` | a longer gap between TOF lines (ESP32 ms) counts as a lost line | next checker run |
| `s05.tx_gap_max_ms` | `200` | longest Pi silence allowed on the wire (HB due every 100 ms) | next checker run |
| `s05.status_period_ms` | `1000` | STATUS sent this often during the soak (link_test.py setting, checked here) | next checker run |
| `s05.preempt_evt_max_ms` | `100` | EVT CANCELLED must arrive within this long of the ACK of the command that replaced it | next checker run |
| `s05.vel_duration_tol_ms` | `60` | (b): EVT DONE of VEL 300 300 1000 lands 1000 ms after its start, plus or minus this | next checker run |
| `s05.min_dist_mm` | `20` | (c): EVT DONE dist must be at most minus this (backward really moved) | next checker run |
| `s05.min_deg` | `5` | (d): EVT DONE deg must be at most minus this (clockwise really turned) | next checker run |
| `s05.watchdog_min_ms` | `480` |  | next checker run |
| `s05.watchdog_max_ms` | `540` |  | next checker run |
| `s05.watchdog_silence_ms` | `1500` | --watchdog: how long the Pi stays silent (link_test.py setting, checked here) | next checker run |
| `s07.run_minutes` | `10` | robotd must hold the link this long | next checker run |
| `s07.ack_max_ms` | `50` | protocol.md: ACK within 50 ms | next checker run |
| `s07.reply_timeout_ms` | `500` | no ACK or REJ by then counts as unanswered | next checker run |
| `s07.tof_period_ms` | `100` |  | next checker run |
| `s07.tof_gap_max_ms` | `180` | a longer gap between TOF lines (ESP32 ms) counts as a lost line | next checker run |
| `s07.tx_gap_max_ms` | `200` | longest Pi silence allowed on the wire | next checker run |
| `s07.min_cycles` | `40` |  | next checker run |
| `s07.min_dist_mm` | `20` | back: EVT DONE dist at most minus this | next checker run |
| `s07.min_deg` | `5` | pivots: EVT DONE deg at least this, with the right sign | next checker run |
| `s07.preempt_evt_max_ms` | `100` | brake: EVT CANCELLED within this long of the BRAKE ACK | next checker run |
| `s07.tier0_max` | `0` | the ToF is clear, so any Tier 0 stop is a fail | next checker run |
| `s06a.speed_tol_pct` | `10` | each preset: mean measured speed per side within this of the target | next checker run |
| `s06a.min_samples` | `10` | settled samples needed per preset (2 s hold minus settle_ms at 50 ms) | next checker run |
| `s06a.ripple_max_pct` | `5` |  | next checker run |
| `s06a.peak_dev_max_pct` | `15` |  | next checker run |
| `s06a.settle_ms` | `700` | samples before this, after a target change, are the start-up and not judged | next checker run |
| `s06a.step_overshoot_max_pct` | `25` | step 200 -> 420 -> 200: overshoot past the new target, as a share of the step | next checker run |
| `s06a.step_settle_ms` | `800` | from then on every sample within speed_tol_pct of the new target | next checker run |
| `s06a.stall_max_ms` | `1000` | held wheel: EVT STALL within this of sending the VEL. Held still: STALL_MS 500. Dragging (fw 2.1.2): 300 ms grace + 500 ms under 25% + 80 ms speed window, about 900 | next checker run |
| `s06a.stall_required` | `true` |  | next checker run |
| `s06a.up` | `{}` | wheels up: the common values | next checker run |
| `s06a.floor.ripple_max_pct` | `8` |  | next checker run |
| `s06a.floor.peak_dev_max_pct` | `20` |  | next checker run |
| `s06a.floor.settle_ms` | `900` |  | next checker run |
| `s06a.floor.step_settle_ms` | `1000` |  | next checker run |
| `s06a.floor.stall_required` | `false` |  | next checker run |
| `s06.fw_min` | `2.1.3` | 6a: HELLO fw this or later (2026-12-04: was a list of exact builds up to 2.4.1-gyro) | next checker run |
| `s06.reply_timeout_ms` | `500` | every command answered (ACK or REJ) within this | next checker run |
| `s06.sign_min_mm_s` | `50` | a6a signs: settled measured speed at least this, in the commanded direction | next checker run |
| `s06.faster_min_mm_s` | `50` | a6a: med (420) measured at least this much above slow (275), each side | next checker run |
| `s06.settle_ms` | `500` | ST samples before this, after a VEL starts, are the start-up | next checker run |
| `s06.stall_max_ms` | `1000` | held wheel: EVT STALL within this of the VEL (still: about 550, dragging: about 900) | next checker run |
| `s06.count_tol_pct` | `15` | DRIVE / UNTIL max / ARC distance: EVT dist within this of the command | next checker run |
| `s06.deg_tol` | `10` | TURN / ARC: EVT deg within this of the command | next checker run |
| `s06.straight_max_deg` | `5` | DRIVE: \|deg\| at most this; TURN: \|dist\| at most straight_max_mm | next checker run |
| `s06.straight_max_mm` | `15` |  | next checker run |
| `s06.arc_dist_tol_pct` | `25` | ARC 400 90: dist near 400 x pi / 2 = 628 (effective track varies) | next checker run |
| `s06.until_tof_max_mm` | `60` | UNTIL with a hand already in range: stops within this distance | next checker run |
| `s06.preempt_evt_max_ms` | `100` | EVT CANCELLED within this of the ACK of the command that replaced it | next checker run |
| `s06.t0_rest_max` | `160` | ST t0 with the wheels still: 150 (plus a few mm for coast at 0 mm/s) | next checker run |
| `s06.t0_creep` | `[165, 190]` | ST t0 while a creep VEL runs (firmware: 175) | next checker run |
| `s06.t0_fast` | `[240, 270]` | ST t0 while a fast VEL runs (firmware: 258) | next checker run |
| `s06.hand_far` | `[215, 245]` | d6d target (book or box), resting on its own: inside fast's scaled threshold (258), outside creep's. Creep's t0 is 175 at the commanded 130 mm/s, but t0 follows the measured speed too, and wheels up a creep VEL overshoots to 200 to 230 mm/s for its first 0.5 s: t0 peaks at 190 to 194 (2.1.3 and 2.2.0 bench runs). Plus about 7 mm of ToF noise on a still target and the 2-frame confirm: 215. Was 185 to 245 (set against 175 alone). | next checker run |
| `s06.hand_near` | `[90, 140]` | d6d target for the hard stop and DOCK: under 150, over the 80 mm DOCK threshold (2.1.3) | next checker run |
| `s06.target_moved_max_mm` | `20` | a ToF target move (need=): ToF center re-read after the move. Wheels up the car does not move, so a change over this means the target moved (a hand, a book sliding): the move is SKIPPED "target moved, repeat" instead of FAIL. A still target reads within about 7 mm. | next checker run |
| `s06.pose_match_mm` | `10` | e6e: ST x after DRIVE vs EVT dist; \|y\| | next checker run |
| `s06.pose_match_deg` | `3` | e6e: ST h after TURN vs EVT deg | next checker run |
| `s06.ack_max_ms` | `50` | protocol.md: ACK within 50 ms. Counted, reported, part of the link check | next checker run |
| `s06.floor_only.battery_min_v` | `11.1` | 3S LiPo typed in at the start and the end: 3.7 V a cell. Stage 02 ran at 11.9 to 11.8 | next checker run |
| `s06.floor_only.ext5v_min_v` | `4.75` | Pi 5 input on the power bank (stage 03 read 4.87 to 4.90; undervoltage at 4.63) | next checker run |
| `s06.floor_only.speed_tol_pct` | `10` | 6a: each preset, VEL held 2 s, mean of each side within this of target | next checker run |
| `s06.floor_only.speed_settle_ms` | `900` | samples before this, after the VEL starts, are the start-up (the s06a floor block) | next checker run |
| `s06.floor_only.drive_dist_tol_mm` | `15` | 6c: DRIVE 1000 slow, tape-measured travel within this | next checker run |
| `s06.floor_only.drive_heading_tol_deg` | `3` | 6c: DRIVE 1000 slow, heading change against line A | next checker run |
| `s06.floor_only.turn_deg_tol` | `5` | 6c: TURN 90, -90 and 180 at slow, against line A | next checker run |
| `s06.floor_only.arc_deg_tol` | `8` | 6c: ARC 500 -90 slow (right, away from line A) | next checker run |
| `s06.floor_only.turn_evt_agree_deg` | `10` | f_turn / f_arc: the tape angle and the EVT deg must agree within this, or FAIL (a face measured crossways to line A reads near +/-90 whatever the car did: 2026-10-31 run 122118, TURN -90 passed at -85.5 by tape with EVT deg=-7) | next checker run |
| `s06.floor_only.until_stop_tol_mm` | `25` | 6c: UNTIL 300 slow toward a box: ToF center at rest within this of 300 | next checker run |
| `s06.floor_only.tier0_stop_min_tof_mm` | `135` | 6d: VEL at each preset toward a box face: Tier 0. Judged on the front-most gap by tape: at least this less the ToF setback (85 mm with set B's 50, 76 with set C's 59). Was tier0_stop_min_mm 130 at the front-most point, written for a 5 mm setback: the same 135 at the ToF face. | next checker run |
| `s06.floor_only.tier0_presets` | `[creep, slow]` | f_tier0 runs these presets only; the others are SKIPPED with the reason below, not FAIL (2026-12-04, set C: med and fast come later) | next checker run |
| `s06.floor_only.tier0_skip_why` | `"med and fast come later, with the arm on"` |  | next checker run |
| `s06.floor_only.dock_standoff_mm` | `[50, 100]` | 6d: DOCK ON, UNTIL <75 + setback> creep toward a box: front-most gap by tape | next checker run |
| `s06.floor_only.pose_drift_pct` | `5` | 6b: 1 m square, encoder pose against the tape at the end, share of the 4 m driven | next checker run |
| `s06.floor_only.align_max_mm` | `3` | start alignment: the two left-side readings to line A agree within this | next checker run |
| `s06.floor_only.floor_grids` | `required` | 6d: open floor and box / shoe / fruit grids at the current tilt (each recorded) | next checker run |
| `s04.fw_min` | `2.2.0` | HELLO fw this or later: 2.2.0 the IMU (2026-12-04: was a list of exact builds up to 2.4.0-gyro) | next checker run |
| `s04.reply_timeout_ms` | `500` | every command answered (ACK or REJ) within this | next checker run |
| `s04.imu_ok_wait_s` | `10` | ST imu=ok within this of the scan step (the boot bias needs 2.5 s with the car still) | next checker run |
| `s04.tof_addr` | `"0x33"` |  | next checker run |
| `s04.imu_addrs` | `["0x6A", "0x6B"]` | either is fine (SA0 low or high); the session reports which | next checker run |
| `s04.bias_max_dps` | `3.0` | \|ST gb\| at most this (LSM6DSOX zero-rate level: +/-1 deg/s typical) | next checker run |
| `s04.drift_minutes` | `5` | the run must be at least this long (2% slack for the polling) | next checker run |
| `s04.drift_max_deg_per_min` | `1.0` | \|gyro heading end - start\| / minutes | next checker run |
| `s04.still_he_max_deg` | `0.5` | the encoder heading moved less than this (the car really was still) | next checker run |
| `s04.imu_rate_min_hz` | `180` | ST irn / 5 s window: the IMU task reads every 5 ms (200 Hz) | next checker run |
| `s04.imu_fail_max` | `0` | failed IMU reads (ST ifl) during the drift and the timing steps | next checker run |
| `s04.turn90_tol_deg` | `2` | 90 left, 90 right: gyro heading change within this of 90 | next checker run |
| `s04.turn360_tol_deg` | `3` | 360 left: within this of 360 | next checker run |
| `s04.turn_still_s` | `1.0` | the heading is read this long after the car is put down | next checker run |
| `s04.turn_jump_max_deg` | `150` | two ST lines (10 Hz) further apart than this cannot be unwrapped: turn slower | next checker run |
| `s04.timing_flush_s` | `11` |  | next checker run |
| `s04.timing_window_s` | `30` |  | next checker run |
| `s04.margin_tof_age_mean_ms` | `3` | an IMU read holds the bus ~0.5 ms; a ToF frame is ~11 transactions, mostly waits | next checker run |
| `s04.margin_tof_age_max_ms` | `15` | maxima are single events (a flash write, WiFi): more room | next checker run |
| `s04.margin_tof_read_mean_ms` | `3` | getAllData, its status polls included | next checker run |
| `s04.margin_tof_gap_max_ms` | `15` | longest gap between two ToF frames | next checker run |
| `s04.margin_loop_mean_us` | `100` | the control loop never touches the bus (pose and ST read the IMU under a spinlock) | next checker run |
| `s04.margin_loop_max_us` | `1000` |  | next checker run |
| `s04.margin_loop_gap_max_ms` | `5` | longest gap between control cycles, POLL ON against OFF. The IMU task runs on core 0 and the loop on core 1, so the IMU should add nothing; 5 ms catches it taking the loop's core | next checker run |
| `s04.tof_age_max_ms` | `200` | absolute, both runs: ToF age max under this (Tier 0 stops at 250, STALE_FRAME_MS) | next checker run |
| `s04.loop_gap_max_ms` | `40` | absolute, both runs: longest gap between control cycles. 20 ms each; the bench saw 20 to 26 ms with POLL OFF and ON alike (the loop body is at most 1 ms: something else holds core 1 for a few ms). A late cycle of 6 ms is 3 mm at 555 mm/s, inside Tier 0's 150 ms latency budget. 40 is one whole missed cycle. Was 25 (20 plus a guess, not measured). | next checker run |
| `s04.tof_gap_max_ms` | `180` | absolute, both runs: TOF lines to the Pi (ESP32 ms), as s05 | next checker run |
| `s04.hand_far` | `[215, 245]` | target inside fast's scaled threshold (258), outside creep's. Creep's t0 is 175 at the commanded 130 mm/s, but t0 follows the measured speed too, and wheels up a creep VEL overshoots to 200 to 230 mm/s for its first 0.5 s: t0 peaks at 190 to 194 (2.1.3 and 2.2.0 bench runs). Plus about 7 mm of ToF noise on a still target and the 2-frame confirm: 215. Was 185 to 245 (set against 175 alone). | next checker run |
| `s04.hand_near` | `[90, 140]` | target under the 150 mm hard stop | next checker run |
| `s04.t0_fast` | `[240, 270]` | EVT TIER0 t0 for the fast VEL at hand_far (firmware: 258) | next checker run |
| `s04.t0_hard` | `150` | EVT TIER0 t0 for the creep VEL at hand_near | next checker run |
| `s04.target_moved_max_mm` | `20` | a ToF target move (need=): ToF center re-read after the move. Wheels up the car does not move, so a change over this means the target moved (a hand, a book sliding): the move is SKIPPED "target moved, repeat" instead of FAIL. A still target reads within about 7 mm. | next checker run |
| `trial.fw_min` | `2.3.1` | 2.3.1: the yaw calibration per set (WHEELS YAW), ST tpd / ycal; 2.4.0 gyro motion. This build or any later one (was a list of exact builds that stopped at 2.4.0, 2026-12-04) | next checker run |
| `trial.fw_min_set` | `{C: 2.4.5}` | set C (WHEELS C) appeared in 2.4.5-wheelc | next checker run |
| `trial.start_tof` | `[1500, 1700]` | ToF center at the start mark (front tyres about 1.55 m from the box face) | next checker run |
| `trial.rest_s` | `1.0` | wait after a stop before the rest readings (brake hold 300 ms, coast, settle) | next checker run |
| `trial.rest_lines` | `10` | TOF lines (100 ms apart) read at rest; the median is the reading | next checker run |
| `trial.rest_frames_min` | `8` | fewer lines than this at rest: no usable reading | next checker run |
| `trial.rest_spread_max_mm` | `15` | a still box face reads within about 7 mm (2026-10-29 bench); more means something moved or the face is not square, so the distance scale would be wrong: repeat. The data-validity mark (judged on set A, flagged on set B) | next checker run |
| `trial.rest_spread_from_mm` | `500` | ...up to this range; beyond it the limit grows by rest_spread_per_m_mm per metre: | next checker run |
| `trial.rest_spread_per_m_mm` | `20` | 17 mm at 0.6 m, 29 at 1.2 m, 37 at 1.6 m. The ToF's noise grows with range: a still wall at 1.6 m spread 16 to 29 mm on 2026-10-30, so 15 marked good far readings bad | next checker run |
| `trial.scale_stop_tof_mm` | `650` | stop when the ToF center reads this or less (about 0.6 m; creep coasts 5 mm) | next checker run |
| `trial.scale_max_mm` | `1300` | backstop on the encoders (the run is about 1 m) | next checker run |
| `trial.tpm_range_frac` | `[0.80, 1.25]` | measured ticks/mm within this of the set's diameter estimate, as WHEELS CAL accepts; outside it the measurement went wrong (the box moved, the ToF saw something else) and the save is not offered | next checker run |
| `trial.spin_timeout_s` | `30` | creep spins at about 42 deg/s without slip (9 s); 30 s leaves room for stuck time | next checker run |
| `trial.spin_settle_ms` | `500` | stuck time is counted from this long after the spin starts (the wheels spinning up) | next checker run |
| `trial.spin_stuck_dps` | `5` | gyro turn rate under this while the spin is commanded counts as stuck | next checker run |
| `trial.yaw_a_tpd` | `7.006` | set A's yaw calibration (ticks/deg, hardwood): slip is against its wheel travel per degree, 7.006 / 2.29 = 3.06 mm, on both sets | next checker run |
| `trial.tpd_range_frac` | `[0.60, 1.50]` | the ticks/deg offered for WHEELS YAW must be within this x the estimate (7.006 x the set's ticks/mm / 2.29), the range fw 2.4.0 accepts. From measured values, 2026-10-30 against the gyro: A 0.86 (creep) to 0.96 (slow), B 0.77 to 0.90; 2.3.1's 0.80 refused B's creep 4.923. The slow spin's value is offered (TURN runs at slow most often) | next checker run |
| `trial.straight_mm` | `1200` | VEL slow for this much on the encoders (the 2.5 m area and the slow Tier 0 range leave about 1.2 m from the start mark) | next checker run |
| `trial.straight_stop_tof_mm` | `450` | backstop: stop when the ToF center reads this (well above slow's Tier 0, 203) | next checker run |
| `trial.ripple_skip_s` | `1.0` | from the phase start: the spin-up (the controller settles in about 0.5 s) | next checker run |
| `trial.ripple_turn_band` | `[0.85, 1.15]` | search this x (mean speed / (pi x diameter from wheels.yaml)) for the turn rate | next checker run |
| `trial.ripple_noise_hz` | `[0.3, 4.0]` | the "rest": median Fourier amplitude over these frequencies, the turn band left out | next checker run |
| `trial.ripple_turn_ratio` | `3.0` | the component "shows" at this many times the rest... | next checker run |
| `trial.ripple_turn_min_frac` | `0.02` | ...and at least 2% of the mean speed | next checker run |
| `trial.ripple_turns_min` | `2.0` | fewer wheel turns in the window than this: too short to tell | next checker run |
| `trial.brake_max_mm` | `1700` | backstop on the encoders (the box is about 1.55 m from the tyres) | next checker run |
| `trial.brake_timeout_s` | `12` |  | next checker run |
| `trial.brake_gap_min_mm` | `50` | Reported, not judged: Tier 0 should leave at least this much at the tyres (ToF at rest less the 50 mm setback); the V2.1 dock stand-off is 50 to 100 mm. Safety: med is not run when slow stopped closer than this or without an EVT TIER0 | next checker run |
| `yolo_check.sample_s` | `3.0` | frames per mark (about 30 at 10 Hz) | next checker run |
| `yolo_check.detect_min` | `0.5` | the orange on at least this share of a mark's frames | next checker run |
| `yolo_check.bearing_tol_deg` | `5` | median bearing within this of 0 or +-20 | next checker run |
| `yolo_check.dist_tol_frac` | `0.20` | ground-plane distance within this share of the true lens-to-middle distance, at the side marks (outside the ToF's centre cone); straight ahead it is reported | next checker run |
| `ball_check.settle_s` | `1.5` | the start of each window is skipped (the ball being placed) | next checker run |
| `ball_check.bearing_max_deg` | `10` | a sports ball within this of straight ahead is the ball on the mark | next checker run |
| `ball_check.detect_min` | `0.5` | the ball on at least this share of a window's frames | next checker run |
| `ball_check.dist_tol_frac` | `0.20` | median ground-plane distance within this share of the mark (lens to the ball's middle) | next checker run |
| `gyro_scale.scale` | `0.994` | the factor under test (artifacts/s6b/calibration.json: 0.994035, sessions 0.9937 to 0.9946) | next checker run |
| `gyro_scale.baseline` | `"20261114-090000"` | Check drive 2026-11-14 07:46, fw 2.4.1, anchors off: 1216 mm, -5.6 deg, p90 448 mm | next checker run |
| `gyro_scale.min_fw` | `"2.4.4"` | the firmware to flash for IMU SCALE (2.4.3 had the 340 ms Tier 0, never flashed) | next checker run |
| `gyro_scale.route_len_frac` | `0.25` | the trail within this share of the baseline's length (65.1 m): the same route | next checker run |
| `gyro_scale.min_home_visits` | `2` |  | next checker run |
| `gyro_scale.loop_closure_max_deg` | `4.0` | heading at tag 10 on the return (s5_validation's mark), and no worse than the baseline | next checker run |
| `ball_ladder.capture_s` | `6` | recorded per mark | next checker run |
| `ball_ladder.fps` | `10` | frames per second in the capture (YOLO on each) | next checker run |
| `ball_ladder.bearing_tol_deg` | `8` | a sports ball within this of the mark's bearing is the ball on the mark | next checker run |
| `ball_ladder.near_max_mm` | `2100` | lens range up to this (the 1.0 to 2.0 m marks, edges): detect_min / dist_tol_frac; farther: _far | next checker run |
| `ball_ladder.detect_min` | `0.6` | the ball on at least this share of a mark's frames | next checker run |
| `ball_ladder.dist_tol_frac` | `0.15` | median range within this share of the mark's | next checker run |
| `ball_ladder.detect_min_far` | `0.3` |  | next checker run |
| `ball_ladder.dist_tol_frac_far` | `0.30` |  | next checker run |
| `ball_ladder.vlm_agree_frac` | `0.25` | ladder-gemini: Gemini's range within this share of YOLO's prints AGREE (a comparison, not a pass mark) | next checker run |
| `tagcheck.log_s` | `5.0` | each Log records this long | next checker run |
| `tagcheck.live_window_s` | `3.0` | the live view's decode rate is over this long | next checker run |
| `tagcheck.head_decode_min` | `0.90` | head-100 and head-200: the tag decoded on at least this share of frames | next checker run |
| `tagcheck.head_dist_tol_frac` | `0.05` | head-100 and head-200: median distance within this share of the nominal | next checker run |
| `tagcheck.side_decode_min` | `0.80` | side45-200: decode share (distance reported, not graded) | next checker run |
| `tagcheck.far_decode_min` | `0.50` | head-300: decode share for the bonus (never a fail) | next checker run |
| `s3_joystick.min_sessions` | `1` | teleop sessions in the run, each with its end line | next checker run |
| `s3_joystick.end_stop_max_ms` | `200` | a session's end: STOP on the wire within this before its end line | next checker run |
| `s3_joystick.stop_cmd_max_ms` | `50` | a stop line's BRAKE / STOP on the wire within this (Tier 0: the reader's STOP after the EVT) | next checker run |
| `s3_joystick.still_mm_s` | `30` | both wheels (ST vl, vr) under this: the car is stopped | next checker run |
| `s3_joystick.release_stop_max_ms` | `600` | released while moving: still within this (ST every 100 ms after a stop) | next checker run |
| `s3_joystick.settle_ms` | `600` | the stopping distance is to the pose this long after the release (or when still, later) | next checker run |
| `s3_joystick.stop_dist_max_mm.slow` | `60` | first guess from the coast after a brake (docs/measurements.md) and the time to the wire | next checker run |
| `s3_joystick.stop_dist_max_mm.med` | `110` | first guess, as slow: set both from the first floor run | next checker run |
| `s3_joystick.deadman_slack_ms` | `80` | a dead-man stop at most the session's deadman_ms + this after the last stick update | next checker run |
| `s3_joystick.pivot_min_deg` | `30` | pivots both ways: one pivot run each way turning at least this (tick lines' heading) | next checker run |
| `s3_joystick.stick_age_median_max_ms` | `150` | the stick's age over the moving ticks, median (the page sends at joystick.py STICK_HZ) | next checker run |
| `s4_mapping.min_panoramas` | `10` | complete panoramas (six frames each) in the session | next checker run |
| `s4_mapping.heading_tol_deg` | `5` | every panorama frame within this of its target heading (gyro, set B) | next checker run |
| `s4_mapping.max_trail_gap_ms` | `1000` | no gap between trail pose rows longer than this | next checker run |
| `s4_mapping.tags_seen` | `[10, 11, 12, 13]` | each seen at least once during the session | next checker run |
| `s4_mapping.anchors_judged` | `[11, 12, 13]` | these anchors' estimates must be within the limits below | next checker run |
| `s4_mapping.anchor_spread_mm` | `200` | an anchor's weighted position spread at most this... | next checker run |
| `s4_mapping.anchor_heading_spread_deg` | `6` | ...its face heading's weighted spread at most this... | next checker run |
| `s4_mapping.anchor_min_sightings` | `10` | ...from at least this many usable sightings... | next checker run |
| `s4_mapping.anchor_min_heading_sightings` | `5` | ...and this many within mapping.yaml heading_max_dist_mm | next checker run |
| `s5_validation.anchor_min_sightings` | `10` | sightings of the anchor in the solve... | next checker run |
| `s5_validation.anchor_min_heading_sightings` | `5` | ...and this many within posefilter.anchor_max_mm (the tag's angle trusted) | next checker run |
| `s5_validation.anchor_sd_mm` | `60` | the corrected position's 1-sigma (the ellipse's long axis) at most this plus... | next checker run |
| `s5_validation.anchor_sd_per_m_mm` | `12` | ...this for every metre from the home tag (the trail to a far anchor carries drift the correction only bounds; the places around it share that offset). 120 mm at 5 m | next checker run |
| `s5_validation.anchor_heading_sd_deg` | `2.5` | ...the facing's 1-sigma at most this... | next checker run |
| `s5_validation.anchor_visits_agree_mm` | `150` | ...and every two visits' positions (each from its own sightings, on the corrected trail) within this | next checker run |
| `s5_validation.anchors_live` | `[11, 12, 13]` | each of these corrected the pose during the drive... | next checker run |
| `s5_validation.anchor_fixes_min` | `3` | ...at least this many times (POSE SET rows with src tag<id>) | next checker run |
| `s5_validation.min_trail_m` | `25` | the drive was at least this long | next checker run |
| `s5_validation.min_home_visits` | `2` | tag 10 seen at the start and on the way back | next checker run |
| `s5_validation.loop_closure_max_mm` | `200` | at tag 10 on the last visit, robotd's pose (anchors live) against the tag | next checker run |
| `s5_validation.loop_closure_max_deg` | `4` |  | next checker run |
| `s5_validation.min_repeat_m` | `5` | repeat passes (mapping.yaml overlap_mm, overlap_gap_s) over at least this much trail | next checker run |
| `s5_validation.separation_p90_max_mm` | `200` | ...90% of them at most this far apart | next checker run |
| `s5_validation.visits_agree_max_mm` | `150` | each anchor's visits (positions from robotd's poses) within this of each other | next checker run |
| `s6_labels.required_labels` | `[digital piano, island, refrigerator, couch, coffee table, dining table, stairs]` |  | next checker run |
| `s6_labels.landmark_uncertainty_mm` | `1000` | Conservative major-axis proxy; proposed review threshold, not navigation accuracy. | next checker run |
| `s6_labels.known_limits` | `{20261113-090000: [key landmark uncertainty]}` | per session: these checks print WARN, not FAIL (accepted; docs/history.md, stage 6) | next checker run |
| `s7_navigation.required_targets` | `[piano, coffee_table, living_couch, family_couch, island]` |  | next checker run |
| `s7_navigation.repeats` | `2` |  | next checker run |
| `s7_navigation.tyre_gap_error_max_mm` | `300` | taped front tyres to the landmark's nearest face, against the result's planned_tyre_gap_mm | next checker run |
| `s7_navigation.bearing_error_max_deg` | `12` | the result's bearing_error_deg, with the end frame's landmark in its middle third | next checker run |
| `s7_navigation.elapsed_max_s` | `180` |  | next checker run |
| `s7_navigation.tier0_max` | `0` |  | next checker run |
| `s7_navigation.speed_cap_mm_s` | `420` |  | next checker run |
| `s7_navigation.required_refusals` | `[unknown_landmark, teleop_active]` |  | next checker run |
| `s7_navigation.blocked_recovery_required` | `true` |  | next checker run |
| `s8_find.required_targets` | `[console table, [couch, fireplace], island]` | One floor setup and dock per entry (a list: any one). 2026-11-22: console table for the piano; the family area couch or the fireplace, whichever has no rug; the island, the ball on the tile >= 0.5 m from its edge. No rug near any ball; one ball in the room | next checker run |
| `s8_find.dock_gap_min_mm` | `50` | Tape measure, front tyres to the ball at dock, before celebrating | next checker run |
| `s8_find.dock_gap_max_mm` | `100` |  | next checker run |
| `s8_find.dock_error_max_mm` | `25` | Maximum difference between the reported and measured dock gaps | next checker run |
| `s8_find.elapsed_max_s` | `420` | Whole operation including landmark navigation and celebration | next checker run |
| `s8_find.search_looks_max` | `6` | Ahead, each side, one closer look, facing the best, one last-bearing look | next checker run |
| `s8_find.total_pivot_max_deg` | `380` | Search, approach and the wiggle (sim worst 303, 2026-11-22: all three looks always taken, then a pivot to the best), allowing turn error | next checker run |
| `s8_find.tier0_max` | `0` | No unexpected firmware safety stop on a passing floor run | next checker run |

## ESP32 flash (set by protocol commands, docs/protocol.md)

| Name | Set with | What it does | Takes effect |
|---|---|---|---|
| active wheel set | `WHEELS A\|B\|C` | which set's calibration the firmware uses (shown in HELLO, ST) | at once, saved in flash |
| ticks/mm per set | `WHEELS CAL <set> <ticks/mm>` | distance, speed control, pose, Tier 0's speed | at once, saved in flash |
| ticks/deg per set | `WHEELS YAW <set> <ticks/deg>` | encoder heading (fallback when the gyro is off) | at once, saved in flash |

Current values: HELLO and ST (`tpm`, `tpd`) in any run's bridge.log.

## `firmware/robot_v21/config.h`

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `FW_VERSION` | `"2.4.8-pinfix"` | 2.4.8 (2026-12-06): safety: R_IN2 moved from GPIO 14 to 33 (14 is pulled up | re-flash |
| `PROTO_VERSION` | `1` |  | re-flash |
| `L_IN1` | `25` |  | re-flash |
| `L_IN2` | `26` |  | re-flash |
| `R_IN1` | `27` |  | re-flash |
| `R_IN2` | `33` | fw 2.4.8: was 14. Needs no pull-up at reset and no boot role (32 / 33 qualify) | re-flash |
| `OLD_R_IN2_PIN` | `14` | fw 2.4.8: spare. Driven LOW first thing in setup(), so a wire left on it is harmless. | re-flash |
| `PWM_FREQ` | `20000` |  | re-flash |
| `PWM_BITS` | `8` |  | re-flash |
| `R_SIDE_INVERTED` | `1` | right side runs backward for the same command: flipped at the final motor write | re-flash |
| `ENC_LF_A` | `34` |  | re-flash |
| `ENC_LF_B` | `35` |  | re-flash |
| `ENC_RF_A` | `36` |  | re-flash |
| `ENC_RF_B` | `39` |  | re-flash |
| `PI_RX_PIN` | `16` | UART2 RX, from Pi header pin 8 | re-flash |
| `PI_TX_PIN` | `17` | UART2 TX, to Pi header pin 10 | re-flash |
| `PI_BAUD` | `115200` |  | re-flash |
| `PI_RX_BUF_BYTES` | `1024` | about 90 ms of traffic at 115200, covers a flash write stall | re-flash |
| `LINE_MAX_CHARS` | `400` |  | re-flash |
| `WATCHDOG_MS` | `500` | REMOTE: this long without a valid line from UART2 stops the car and drops to IDLE | re-flash |
| `BENCH_HB_ANY_PORT` | `0` | 1 = USB and WiFi lines feed the watchdog too (bench tests without the Pi). Keep 0 | re-flash |
| `LOG_PI_TRAFFIC` | `1` | copy Pi commands and replies (not HB, not TOF) into the log as "PI< " / "PI> " | re-flash |
| `TOF_STREAM_MS` | `100` | TOF line to the Pi in REMOTE | re-flash |
| `BRAKE_HOLD_MS` | `300` | active brake after BRAKE, a finished VEL, a Tier 0 stop, a watchdog stop or a mode change | re-flash |
| `CMD_QUEUE_DEPTH` | `16` | received lines waiting for the control loop | re-flash |
| `TX_QUEUE_DEPTH` | `16` | replies waiting for a port | re-flash |
| `TOF_L_COL_FIRST` | `0` |  | re-flash |
| `TOF_L_COL_LAST` | `3` |  | re-flash |
| `TOF_R_COL_FIRST` | `4` |  | re-flash |
| `TOF_R_COL_LAST` | `7` |  | re-flash |
| `VEL_MAX_MS` | `3000` | longest single VEL. Longer is REJ bad_args | re-flash |
| `SPEED_FAST_MM_S` | `555` | fast preset: speeds are clamped to this | re-flash |
| `BACKWARD_CAP_MM` | `150` | per command, ESP32 enforced (REJ before, and checked on the encoders while running) | re-flash |
| `TICKS_PER_MM` | `2.29f` | stage 02, hardwood, wheel set A. Motion code uses ticksPerMm() (wheels.h), AUTO none | re-flash |
| `WHEEL_A_DIAMETER_MM` | `67.5f` | hard wheels, tape removed (2026-10-29, to be measured) | re-flash |
| `WHEEL_B_DIAMETER_MM` | `73.5f` | soft rubber, foam-stuffed, loaded: axle height x 2 (2026-10-30, fw 2.4.0; 75 unloaded) | re-flash |
| `WHEEL_C_DIAMETER_MM` | `90.0f` | loaded, measured on the floor 2026-12-04 | re-flash |
| `WHEEL_C_TPM_SEED` | `1.684f` | set C's estimate until WHEELS CAL C saves a measured value: set B's measured | re-flash |
| `WHEEL_C_HALF_TRACK_MM` | `100.0f` | the yaw estimate's half-track: rear track 200 mm (tyre centres, 2026-12-04) / 2. | re-flash |
| `WHEEL_A_TICKS_PER_MM` | `TICKS_PER_MM` |  | re-flash |
| `WHEEL_CAL_MIN_FRAC` | `0.80f` | WHEELS CAL accepts 0.80 to 1.25 x the diameter estimate; outside that the | re-flash |
| `WHEEL_CAL_MAX_FRAC` | `1.25f` | measurement went wrong (REJ bad_args), and a wrong value would skew Tier 0 | re-flash |
| `WHEEL_UNCAL_MARGIN` | `0.85f` | uncalibrated set: Tier 0 speed and backward travel / this (wheels.h) | re-flash |
| `YAW_CAL_MIN_FRAC` | `0.60f` | WHEELS YAW accepts 0.60 to 1.50 x the estimate (set A's yaw calibration scaled | re-flash |
| `YAW_CAL_MAX_FRAC` | `1.50f` | by ticks/mm). fw 2.4.0: was 0.80. Measured against the gyro 2026-10-30: A 0.86 | re-flash |
| `ENC_FWD_SIGN` | `(-1)` | with step 07b's saved signs both counters read negative going forward (CLAUDE.md) | re-flash |
| `VEL_TABLE_N` | `8` |  | re-flash |
| `SPEED_CONTROL` | `1` | 0 = VEL open loop as in stage 05 | re-flash |
| `SPD_KP` | `0.10f` | PWM per mm/s of error | re-flash |
| `SPD_KI` | `0.60f` | PWM per (mm/s x s): integral time Kp/Ki = 0.17 s | re-flash |
| `SPD_I_MAX_PWM` | `40` | the integral term never adds or removes more than this | re-flash |
| `VEL_PWM_MAX` | `255` | headroom above the fast preset's 235 for load and a sagging battery | re-flash |
| `WHEEL_RUN_MIN_PWM` | `150` | lowest PWM once a wheel is turning. Starting from rest still needs | re-flash |
| `WHEEL_PWM_EXTRA_A` | `0` | set A: the table's own set | re-flash |
| `WHEEL_PWM_EXTRA_B` | `0` | set B: ran on the table unchanged (2026-10-30 on) | re-flash |
| `WHEEL_PWM_EXTRA_C` | `8` | set C: first guess, the floor calibration sets it | re-flash |
| `WHEEL_RUN_PWM_EXTRA_A` | `0` |  | re-flash |
| `WHEEL_RUN_PWM_EXTRA_B` | `0` |  | re-flash |
| `WHEEL_RUN_PWM_EXTRA_C` | `(-4)` |  | re-flash |
| `WHEEL_SLIDE_A_MM` | `0.0f` |  | re-flash |
| `WHEEL_SLIDE_B_MM` | `0.0f` |  | re-flash |
| `WHEEL_SLIDE_C_MM` | `5.0f` | mm of slide at 100 mm/s: 8 at creep, 38 at slow, 88 at med, 154 at fast | re-flash |
| `WHEEL_STOP_CMD_A` | `0` |  | re-flash |
| `WHEEL_STOP_CMD_B` | `0` |  | re-flash |
| `WHEEL_STOP_CMD_C` | `1` |  | re-flash |
| `WHEEL_KICK_A_MM` | `0.0f` |  | re-flash |
| `WHEEL_KICK_B_MM` | `0.0f` |  | re-flash |
| `WHEEL_KICK_C_MM` | `3.0f` | 5 ticks at 1.71 ticks/mm; on the fake 3 mm peaks at 125 to 129 mm/s, 5 mm at 165 | re-flash |
| `KICK_HOLD_MS` | `((SPEED_WINDOW_LOOPS + 1) * CONTROL_PERIOD_MS)` | 100 ms | re-flash |
| `KICK_MAX_MM_S` | `(SPEED_CREEP_MM_S + 30)` | the kick only for a move that starts at creep (target up to | re-flash |
| `WHEEL_T0_EXTRA_A_MM` | `0` |  | re-flash |
| `WHEEL_T0_EXTRA_B_MM` | `0` |  | re-flash |
| `WHEEL_T0_EXTRA_C_MM` | `9` |  | re-flash |
| `WHEEL_MOVE_TURN_A` | `1.0f` |  | re-flash |
| `WHEEL_MOVE_TURN_B` | `1.0f` |  | re-flash |
| `WHEEL_MOVE_TURN_C` | `0.40f` |  | re-flash |
| `SPD_MOVING_MM_S` | `30` | a wheel counts as turning above this (in the commanded direction)... | re-flash |
| `SPD_STOPPED_MS` | `200` | ...and as stopped again after this long below it | re-flash |
| `SPEED_WINDOW_LOOPS` | `4` | speed estimate spans 4 control cycles (80 ms) of encoder edges | re-flash |
| `SPEED_ZERO_MS` | `200` | no edge for this long: speed reads 0 (slower than 1 tick per 200 ms) | re-flash |
| `ENC_GLITCH_TICKS` | `12` | a per-cycle tick count that jumps by more than this is noise (13 m/s^2) | re-flash |
| `STALL_MS` | `500` | a commanded wheel that moves fewer than STALL_MIN_TICKS forward... | re-flash |
| `STALL_MIN_TICKS` | `3` | ...in this long stops the VEL with EVT STALL (wrong direction counts as none) | re-flash |
| `STALL_SLOW_FRAC` | `0.25f` |  | re-flash |
| `STALL_SLOW_MS` | `500` |  | re-flash |
| `STALL_GRACE_MS` | `300` |  | re-flash |
| `SPEED_CREEP_MM_S` | `130` |  | re-flash |
| `SPEED_SLOW_MM_S` | `275` |  | re-flash |
| `SPEED_MED_MM_S` | `420` |  | re-flash |
| `DRIVE_MAX_MM` | `3000` | DRIVE forward and UNTIL max_mm. Backward stays BACKWARD_CAP_MM (REJ backward_cap) | re-flash |
| `TURN_MAX_DEG` | `360` | TURN and ARC | re-flash |
| `ARC_MIN_RADIUS_MM` | `300` | decided 2026-10-22. Tighter arcs put the inner wheel under the speed controller's | re-flash |
| `ARC_MAX_RADIUS_MM` | `5000` |  | re-flash |
| `UNTIL_MIN_MM` | `20` | ToF minimum range | re-flash |
| `UNTIL_MAX_MM` | `2000` |  | re-flash |
| `DECEL_PER_S` | `3.0f` |  | re-flash |
| `SETTLE_MS` | `300` |  | re-flash |
| `COAST_N` | `8` |  | re-flash |
| `DRIVE_TRACK_GAIN` | `2.0f` |  | re-flash |
| `DRIVE_TRACK_MAX_FRAC` | `0.2f` |  | re-flash |
| `MOTION_TIMEOUT_FACTOR` | `2.0f` |  | re-flash |
| `MOTION_TIMEOUT_EXTRA_MS` | `1500` |  | re-flash |
| `MOTION_TIMEOUT_MAX_MS` | `20000` |  | re-flash |
| `GYRO_LATENCY_MS` | `8` | a gyro sample is at most 5 ms old (IMU task) plus 2.4 ms (416 Hz) | re-flash |
| `GYRO_CAP_FRAC` | `1.5f` |  | re-flash |
| `GYRO_CAP_EXTRA_MM` | `30` |  | re-flash |
| `HOLD_KP` | `6.0f` | mm/s per degree | re-flash |
| `HOLD_KI` | `6.0f` | mm/s per (degree x s) | re-flash |
| `HOLD_MAX_FRAC` | `0.10f` |  | re-flash |
| `UNTIL_CONFIRM_FRAMES` | `2` |  | re-flash |
| `UNTIL_LATENCY_MS` | `70` | one more frame at about 15 fps | re-flash |
| `TIER0_LATENCY_MS` | `150` | two frames at about 15 fps (one to confirm) plus one control cycle. 2.4.2's 340 (the | re-flash |
| `TIER0_CONFIRM_FRAMES` | `2` |  | re-flash |
| `DOCK_HARD_STOP_MM` | `80` | was 40 (2.1.2), set for a 5 mm setback; creep coast is 5 mm | re-flash |
| `IMU_ENABLE` | `1` | 0 = never touch the IMU (the I2C bus exactly as in 2.1.3) | re-flash |
| `IMU_HEADING` | `1` | at boot: 1 = IMU ON (pose heading from the gyro when healthy), 0 = IMU OFF | re-flash |
| `IMU_FWD_AXIS` | `0` |  | re-flash |
| `IMU_FWD_SIGN` | `1` |  | re-flash |
| `IMU_LEFT_AXIS` | `1` |  | re-flash |
| `IMU_LEFT_SIGN` | `1` |  | re-flash |
| `IMU_UP_AXIS` | `2` |  | re-flash |
| `IMU_UP_SIGN` | `1` |  | re-flash |
| `IMU_GYRO_CTRL2` | `0x64` | CTRL2_G: ODR 416 Hz (0110), 500 dps (01), not 125 dps | re-flash |
| `IMU_GYRO_DPS_PER_LSB` | `0.0175f` |  | re-flash |
| `IMU_ACCEL_CTRL1` | `0x40` | CTRL1_XL: 104 Hz, +/-2 g; only read for the boot mounting check | re-flash |
| `IMU_G_PER_LSB` | `0.000061f` |  | re-flash |
| `IMU_PERIOD_MS` | `5` | gyro read period (IMU task, core 0) | re-flash |
| `IMU_I2C_TIMEOUT_MS` | `10` | one IMU transaction gives up after this (Wire's own default is 50) | re-flash |
| `IMU_TASK_PRIO` | `3` | above the ToF (1) and comm (2) tasks: reads land on time. Each read holds the | re-flash |
| `IMU_BIAS_BOOT_MS` | `2000` |  | re-flash |
| `IMU_STILL_MS` | `500` |  | re-flash |
| `IMU_BIAS_WIN_MS` | `500` |  | re-flash |
| `IMU_BIAS_GAIN` | `0.1f` |  | re-flash |
| `IMU_BIAS_STEP_MAX_DPS` | `0.5f` |  | re-flash |
| `IMU_STILL_STD_DPS` | `0.5f` | LSM6DSOX rate noise is about 0.05 deg/s rms at this bandwidth; a hand on | re-flash |
| `IMU_BIAS_MAX_DPS` | `10.0f` | a boot bias beyond this is a fault, not a bias (datasheet zero-rate level +/-1) | re-flash |
| `IMU_FAIL_LIMIT` | `5` |  | re-flash |
| `IMU_RETRY_MS` | `2000` |  | re-flash |
| `IMU_CHECK_MS` | `1000` |  | re-flash |
| `IMU_SCALE_DEFAULT` | `1.000f` |  | re-flash |
| `IMU_SCALE_MIN` | `0.95f` |  | re-flash |
| `IMU_SCALE_MAX` | `1.05f` |  | re-flash |
| `TIMING_WINDOW_MS` | `5000` | loop time and ToF age statistics: ST reports the last full window | re-flash |
| `TOF_ADDR` | `0x33` |  | re-flash |
| `IGNORE_BOTTOM_ROWS` | `1` |  | re-flash |
| `SWAP_LR` | `false` |  | re-flash |
| `ZERO_MEANS_FAR` | `true` |  | re-flash |
| `HARD_STOP_MM` | `150` | Tier 0, all modes | re-flash |
| `BACKOFF_EXIT_MM` | `220` |  | re-flash |
| `PIVOT_MM` | `300` |  | re-flash |
| `PIVOT_EXIT_MM` | `400` |  | re-flash |
| `SLOW_ZONE_MM` | `500` |  | re-flash |
| `CLEAR_MM` | `800` |  | re-flash |
| `TIE_DELTA_MM` | `100` |  | re-flash |
| `BASE_SPEED` | `230` |  | re-flash |
| `MIN_SPEED_SCALE` | `0.85f` |  | re-flash |
| `PIVOT_SPEED` | `190` |  | re-flash |
| `REVERSE_SPEED` | `180` |  | re-flash |
| `WHEEL_MIN_SPEED` | `165` |  | re-flash |
| `MAX_BACKOFF_MS` | `600` |  | re-flash |
| `STEER_GAIN` | `1.0f` |  | re-flash |
| `CONTROL_PERIOD_MS` | `20` |  | re-flash |
| `FAILSAFE_TICK_MS` | `10` | the failsafe interrupt checks loop() this often | re-flash |
| `FAILSAFE_STALL_MS` | `100` | loop() silent this long: motor pins forced LOW, then EVT 0 FAILSAFE and IDLE | re-flash |
| `LOOP_WDT_MS` | `1000` | loop() silent this long: the task watchdog forces the pins LOW and reboots | re-flash |
| `BOOT_HISTORY` | `16` | reset reasons kept in NVS ("boot" namespace), newest last (boot.cpp) | re-flash |
| `STALE_FRAME_MS` | `250` | Tier 0, all modes | re-flash |
| `PRINT_MODE_DEFAULT` | `1` |  | re-flash |
| `EVENT_MIN_GAP_MS` | `150` |  | re-flash |
| `PRINT_COLS` | `false` |  | re-flash |
| `DRY_RUN` | `false` |  | re-flash |
| `FLIP_LIMIT` | `3` | steer-direction changes... | re-flash |
| `FLIP_WINDOW_MS` | `3000` | ...within this window -> oscillation trigger | re-flash |
| `BOX_CLEAR_MM` | `400` | left, center, and right all under this -> boxed-in trigger | re-flash |
| `STOP_LIMIT` | `2` | Tier 0 hard stops... | re-flash |
| `STOP_WINDOW_MS` | `10000` | ...within this window -> repeated-stops trigger | re-flash |
| `TRIGGER_DEBOUNCE_MS` | `300` | a trigger condition must hold this long before firing | re-flash |
| `WIFI_POWER_SAVE_OFF` | `1` | 1 = keep the WiFi radio awake (default ESP32 power save adds latency) | re-flash |
| `COMMIT_SHORT_MS` | `800` | timed-mode turn lengths (used until the yaw calibration exists) | re-flash |
| `COMMIT_MEDIUM_MS` | `1500` |  | re-flash |
| `COMMIT_LONG_MS` | `2500` |  | re-flash |
| `COOLDOWN_MS` | `2000` | no new escalation right after one ends, except boxed-in | re-flash |
| `REVERSE_PHASE_MS` | `400` | blind-reverse portion of reverse_then_* actions | re-flash |
| `TURN_CLEAR_MM` | `1000` | timed mode: an escalation turn ends once the center is clear to this distance... | re-flash |
| `TURN_MAX_MS` | `4500` | ...or after this long, whatever happens | re-flash |
| `TURN_FALLBACK_EXTRA_MS` | `1500` | timed mode (no yaw calibration): extra time allowed beyond the commit time | re-flash |
| `FORWARD_COMMIT_MS` | `1200` | drive straight after the turn before Tier 1 can steer again | re-flash |
| `MAX_REVERSE_MS` | `800` | cap on blind reverse (no rear sensor) | re-flash |
| `BACK_NUDGE_BUDGET_MS` | `800` | total reverse nudges allowed during one turn when something gets too close | re-flash |
| `LOOP_WINDOW_MS` | `45000` | scenes seen again within this window count as a loop | re-flash |
| `THRASH_COUNT` | `5` | this many escalations inside the window flips the direction | re-flash |
| `RANDOM_TIE_MM` | `150` | sides within this of each other are a genuine tie, pick at random | re-flash |
| `ENC_MIN_TICKS_ALIVE` | `5` | fewer ticks than this after 1 s of turning means the encoders are not counting | re-flash |
| `CAL_MAX_MS` | `20000` | calibration spin stops itself after this long | re-flash |
| `CAL_MIN_TICKS` | `20` | calibration rejects a spin where a wheel produced fewer ticks than this | re-flash |
| `SCENE_HEADING_TOL_DEG` | `60.0f` | same scene needs the car to face within this many degrees of the earlier visit | re-flash |
| `SIDE_TURN_MIN_MM` | `250` | outer columns on the side we would swing toward closer than this: turn the other way | re-flash |
| `TURN_AROUND_BASE_DEG` | `140.0f` |  | re-flash |
| `TURN_CLEAR_START_MM` | `800` | step 07b: center clear needed once the minimum angle is reached... | re-flash |
| `TURN_CLEAR_END_MM` | `500` | ...falling to this after TURN_RELAX_DEG more degrees | re-flash |
| `TURN_RELAX_DEG` | `45.0f` |  | re-flash |
| `TURN_EXTRA_MAX_DEG` | `70.0f` | cap = minimum + this | re-flash |
| `DRIVE_LOG_MS` | `1000` | once-per-second DRIVE diagnostics line while moving. 0 = off | re-flash |
| `FAR_MM` | `4000` |  | re-flash |
| `NET_HOSTNAME` | `"robotcar"` | nc robotcar.local 23   and the network port name in the Arduino IDE | re-flash |
| `NET_LOG_PORT` | `23` |  | re-flash |
| `NET_IN_BYTES` | `512` | bytes typed over WiFi, waiting for the comm task | re-flash |
| `LOG_RING_BYTES` | `8192` | RAM buffer between the control loop and the log task; text is dropped (and counted) if it fills | re-flash |
| `LOG_TO_FLASH` | `1` |  | re-flash |
| `LOG_FILE_BYTES` | `49152` | start a new log file after this many bytes | re-flash |
| `LOG_FILES` | `8` | keep at most this many files (oldest deleted first) | re-flash |
| `LOG_KEEP_HOURS` | `6` | delete files created longer ago than this (needs the clock from the internet) | re-flash |
| `LOG_MAX_FLASH_FRACTION` | `0.8f` | never let logs plus a new file take more than this share of the flash partition | re-flash |
| `LOG_STAGE_BYTES` | `6144` | text waits in RAM and is written to flash in batches | re-flash |
| `LOG_FLUSH_IDLE_MS` | `1500` | write a batch once the car has been stopped this long... | re-flash |
| `LOG_FLUSH_MAX_MS` | `120000` | ...or after this long even while driving (a flash write can stall the CPU briefly) | re-flash |
| `LOG_EXPIRE_CHECK_MS` | `60000` |  | re-flash |

## Command line

| Option | Default | What it does | Takes effect |
|---|---|---|---|
| `--port` (pi/robotd.py) | `DEFAULT_PORT` |  | restart robotd |
| `--minutes` (pi/robotd.py) | `0` | stop after this long (default: run until stopped) | restart robotd |
| `--exercise` (pi/robotd.py) | `` | bench pattern of VEL, STOP, BRAKE, GRID (wheels up) | restart robotd |
| `--tag` (pi/robotd.py) | `"s07"` |  | restart robotd |
| `--state-dir` (pi/robotd.py) | `None` | f"map.json, mission.json and robotd.sock (default " f"{worldmap.STATE_DIR}; a test's runs_dir/state when runs_dir is given)" | restart robotd |
| `--voice` (pi/robotd.py) | `"auto"` | auto: speak through a USB speaker when one is plugged in, always save the clips (run folder voice/); wav: clips only; off: no voice; or an ALSA card number | restart robotd |
| `--volume` (pi/robotd.py) | `int(os.environ.get("ROBOT_SPEAKER_VOLUME", 80))` | the USB speaker's volume, set at voice start (default 80, or $ROBOT_SPEAKER_VOLUME); -1 leaves it | restart robotd |
| `--max-speed` (pi/robotd.py) | `SPEED_CAP_MM_S` | f"speed cap of go_to_tag and follow_path, {gototag.CREEP_MM_S} to {gototag.VMAX_MM_S} mm/s " f"(default {SPEED_CAP_MM_S}, this week's cap)" | restart robotd |
| `--camera` (pi/robotd.py) | `None` | run the vision loop (AprilTags, about 10 Hz): the camera, another video device, or a folder of saved JPEGs played in a loop | restart robotd |
| `--yolo` (pi/robotd.py) | `` | with --camera: YOLO on every frame (run robotd with pi/tools/vpython, the YOLO venv): objects for scan_360, approach_object and the world state | restart robotd |
| `--save-frames` (pi/robotd.py) | `` | with --yolo: save the frames of every scan_360 and approach_object to the run's frames/ (recorded clips for replays) | restart robotd |
| `--film` (pi/robotd.py) | `` | with --camera: save frames for the whole of every voice run (the voice adapter brackets each run: the op film) and ask GRID at 5 Hz meanwhile; takes.jsonl lists the takes (filming, 2026-11-01) | restart robotd |
| `--tags` (pi/robotd.py) | `os.environ.get("ROBOT_TAGS") or None` | which printed tags play home and the doorway, overriding tags.yaml in_use without editing it: full = 0 and 1, test = 10 and no doorway; anchors 11 to 13 correct the pose either way (default: $ROBOT_TAGS, else tags.yaml) | restart robotd |
| `--runs-dir` (pi/robotd.py) | `None` | where the run folder goes (default ~/runs; tests) | restart robotd |
| `--maps-dir` (pi/robotd.py) | `None` | f"where mapping sessions go (default {mapping.MAPS_DIR}, whatever " "--runs-dir says; a test's runs_dir/maps when main() is given runs_dir)" | restart robotd |
| `MAX_SPEED` (pi/tools/demo_up.sh) | `420` | med on open floor (decided 2026-11-01); robotd alone defaults to 275 | restart robotd |
| `TAGS` (pi/tools/demo_up.sh) | `"${ROBOT_TAGS:-test}"` |  | restart robotd |
| `VOLUME` (pi/tools/demo_up.sh) | `"${DEMO_VOLUME:-80}"` |  | restart robotd |
| `QUIET` (pi/tools/demo_up.sh) | `0` |  | restart robotd |

## `pi/robotd.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `STATUS_MS` | `1000` |  | code change |
| `HEALTH_S` | `10` |  | code change |
| `FILM_GRID_HZ` | `5` | --film: GRID this often while a take records | code change |
| `FILM_MAX_S` | `660` | a take whose off never came ends after this (the voice adapter fails a run at 600) | code change |
| `RECONNECT_S` | `2.0` |  | code change |
| `CONNECT_TRIES` | `5` |  | code change |
| `SCHEMAS` | `{"protocol": PROTO, "logging": 1, "meta": "meta/1", "robotd_log": 1, "map": worldmap.MAP_SCHEMA,` |  | code change |
| `SPEED_CAP_MM_S` | `275` | everything this week (decided 2026-10-25): the slow preset, and go_to_tag's default | code change |
| `DEBUG_PRESETS` | `{"creep": 130, "slow": 275}` | med and fast are over this week's cap | code change |
| `DRIVE_MAX_MM` | `1000` |  | code change |
| `DRIVE_CLEAR_MM` | `250` | a forward drive needs the ToF minimum (l, c, r) above this | code change |
| `ARC_MARGIN_MM` | `100` | an arc needs the ToF minimum above its forward reach + the ToF setback + this | code change |
| `ARC_MAX_S` | `17.0` | the ESP32 times a command out at 20 s at most: refuse arcs longer than this | code change |
| `TOF_FRESH_MS` | `500` |  | code change |
| `TAG_MAX_MM` | `4000` | tag sightings further than this do not correct the pose (stage 08: 2.3% at 4 to 5 m) | code change |
| `SPEAK_MAX` | `200` |  | code change |
| `LANDMARK_STANDOFF_MM` | `250` | go_to_landmark default: VEL all the way, no DOCK final | code change |
| `SIGHTING_FRESH_MS` | `500` | a behavior starts only on a sighting this recent | code change |
| `WATCHDOG_HELLO_MS` | `500` | an unasked HELLO this soon after EVT 0 WATCHDOG (or FAILSAFE) is the ESP32's own IDLE | code change |
| `ESP32_SILENT_MS` | `500` | no ESP32 line this long when one was due: esp32_silent, latched, said aloud | code change |
| `ESP32_SILENT_REPEAT_S` | `10.0` | the warning again this often while the silence lasts | code change |
| `ESP32_WATCH_S` | `0.1` | the esp32_silent check runs this often | code change |
| `DOCK_FIX_MAX_GAP_MM` | `250` | a home dock fix uses the dock's own gap up to this, else the standard stand-off | code change |
| `VISIBLE_MS` | `500` | tags in the world state's visible list | code change |
| `MOVED_SAY_S` | `2.0` | after a set_down the speaker says it was moved only if the pose is still unanchored | code change |
| `LOOK_STATUS_MS` | `250` | look_round: an ST this often at a stop, so the still window starts without delay | code change |
| `ANCHOR_WAIT_S` | `6.0` | follow_path started with the heading unknown: wait this long at the end for the anchor | code change |
| `APPROACH_TRIES` | `2` | approach-to-anchor spots offered (1.7 m, then 1.4 m) before the note says ask | code change |
| `ABORT_KINDS` | `{"TIER0": "tier0", "STALL": "stall", "TIMEOUT": "esp32_timeout"}` |  | code change |
| `FACE_ARRIVE_TOL_MM` | `60` | a box-face DOCK final that ended on the encoders: the ToF must see the face this close | code change |
| `CAPTURE_SETTLE_MS` | `300` | a frame taken at least this long after the last move ended, so it is not blurred | code change |
| `CAPTURE_WAIT_MS` | `1500` | how long capture waits for such a frame | code change |
| `CAPTURE_STALE_MS` | `1000` | an older frame is still returned, marked stale | code change |
| `JPEG_QUALITY` | `80` |  | code change |
| `SCAN_MM_S` | `130` | creep pivot, VEL only: about 42 deg/s on set A, 51 on set B (2026-10-30) | code change |
| `SCAN_DEG` | `360` | by the gyro (ST hg), the encoder heading when the IMU is not ready | code change |
| `SCAN_STOP_EARLY_DEG` | `3` | the pivot coasts on after the STOP | code change |
| `SCAN_TIMEOUT_S` | `30` |  | code change |
| `ST_HISTORY` | `600` | ST lines kept for the pose at a frame's time (a minute at 10 Hz) | code change |
| `POSE_AT_MAX_MS` | `300` | a frame this far from every ST line gets no pose (not used by the scan) | code change |
| `OBJ_FRAMES` | `60` | object frames kept (6 s at 10 Hz) | code change |
| `OBJ_VISIBLE_MS` | `500` | objects in the world state's visible list, and "in view" for approach_object | code change |
| `APPROACH_MEASURE_GAP_MM` | `350` | the VEL stream ends here: the camera re-measures from 30 to 40 cm (CLAUDE.md), the | code change |
| `APPROACH_STANDOFF_MM` | `75` | front tyres to the object's near side at the end (Demo 3: 50 to 100) | code change |
| `APPROACH_TURN_FIRST_DEG` | `20` | further off than this: one gyro TURN toward it first (fw 2.4.0 ends TURN on the gyro) | code change |
| `APPROACH_EXPECT_DEG` | `25` | after that turn, the object within this of straight ahead | code change |
| `APPROACH_FIND_S` | `1.5` |  | code change |
| `APPROACH_LOST_MS` | `1500` | YOLO misses more frames than the tag detector: the go_to_tag controller waits longer | code change |
| `APPROACH_SETTLE_S` | `0.4` |  | code change |
| `APPROACH_MEASURE_S` | `1.0` | still: median over this many seconds of frames... | code change |
| `APPROACH_MEASURE_MIN` | `3` | ...at least this many with the object | code change |
| `APPROACH_MEASURE_MAX_S` | `3.0` | ...waiting up to this long for them (YOLO drops a near ball in most frames) | code change |
| `FIND_FACE_TOL_DEG` | `5` | find_ball: the best sighting further off the axis than this: one pivot to face it | code change |
| `FIND_RESUMES` | `1` | find_ball: approaches resumed after a lost one when a look sees the ball again | code change |
| `APPROACH_CENTRE_DEG` | `2.0` | off by more: one creep TURN to centre, then measure again | code change |
| `APPROACH_BLIND_MAX_MM` | `450` | the final on the encoders is never longer than this | code change |
| `APPROACH_BLOCK_TOL_MM` | `100` | the ToF centre this much nearer than the object: something taller is in the way | code change |
| `FIND_HOLD_S` | `60` | tag pose resets are held from scan_360's start through the approach_object after it | code change |
| `TELEOP_LINK_MS` | `500` | status shows the stick link ok while the newest stick update is this fresh | code change |
| `TELEOP_HEADING_MS` | `300` | the heading hold uses an ST line at most this old, else it steers on the trim only | code change |
| `TELEOP_VEL_REPEAT_MS` | `100` | a VEL goes out at least this often while moving (and at once when the command changes) | code change |
| `TELEOP_VEL_CHANGE_MM_S` | `5` | ...by this much on either wheel | code change |
| `TELEOP_STATUS_MS` | `100` | STATUS this often while moving and for TELEOP_STOP_WATCH_MS after a stop (the heading | code change |
| `TELEOP_STOP_WATCH_MS` | `1000` | hold, the pose in controller.log, the stopping distance in bridge.log) | code change |
| `TELEOP_SEQS_KEEP` | `200` | the newest command seqs whose Tier 0 / STALL / TIMEOUT EVT stops the car | code change |
| `FRAME_B64_MAX` | `48000` | a reply line stays well under the socket's 64 KB: lower the quality until it fits | code change |
| `PANO_STATUS_MS` | `100` | STATUS this often while a panorama waits for the car to be still or settled | code change |
| `PANO_TURN_SLACK_S` | `6` | a panorama TURN with no EVT after abs(deg) / 20 + this many seconds: cancelled | code change |
| `MAP_RTT_MS` | `3000` | the page's round trip goes into wifi.jsonl while it is at most this old | code change |
| `EXERCISE` | `("fwd", "back", "pivot_cw", "pivot_ccw", "brake", "grid")` |  | code change |

## `pi/robot/car.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `PIVOT_SHIFT_MM` | `20` | skid-steer wander: the pivot point taken this far ahead of the set's pivot centre | code change |
| `PIVOT_MARGIN_MM` | `30` | pivot_clear_mm()'s margin on top of the reach and the ToF setback | code change |

## `pi/robot/gohome.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `PRESET_MM_S` | `{"creep": 130, "slow": 275, "med": 420, "fast": 555}` | docs/protocol.md, speed presets | code change |
| `CHOICES` | `{"open_preset": tuple(PRESET_MM_S), "spin_preset": ("creep", "slow"), "spin_near_preset": ("creep", "slow")}` |  | code change |
| `DEFAULTS` | `{` |  | code change |
| `ZONE_DEG` | `7.5` |  | code change |
| `TOF_TILT_DEG` | `17.5` | docs/measurements.md: tilted up 17 to 18 degrees | code change |
| `TOF_VIEW_DEG` | `30.0` | the 8 columns' outer edges | code change |
| `ROWS` | `7` | rows 0 to 6: row 7 sees the floor (IGNORE_BOTTOM_ROWS = 1) | code change |
| `FAR_MM` | `4000` |  | code change |
| `CARVE_Z_MM` | `15` | a row's height at the point may be this much over the height it was seen at (row heights | code change |
| `EDGE_MM` | `150` | a zone whose neighbour reads this much further sees an obstacle's edge | code change |
| `TOF_C_MAX_MM` | `450` | the TOF line's centre (columns 2 to 5, +/-15 deg) stays inside the corridor under this | code change |
| `T0_HARD_MM` | `150` | docs/protocol.md: Tier 0 = 150 + coast(v) + v x latency | code change |
| `T0_LATENCY_MS_OLD` | `150` | the latency of fw before 2.4.2, whose HELLO has no t0lat= | code change |
| `BACK_CAP_MM` | `150` | docs/protocol.md: the ESP32 caps a backward DRIVE at this | code change |
| `BACK_MIN_MM` | `50` | a back-up shorter than this is not worth a command | code change |
| `SAME_SPOT_MM` | `40` | a pivot that hit Tier 0 is not tried the same way within this | code change |
| `PRE_BACKS_MAX` | `2` | back-ups for a pivot in a row without driving forward in between | code change |
| `TURN_CORR_FRAC` | `0.20` | config.h DRIVE_TRACK_MAX_FRAC: TURN's drift correction cap | code change |
| `PIVOT_BACK_MARGIN_MM` | `30` | a back-up for a pivot clears the ToF to the threshold + this | code change |

## `pi/robot/gototag.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `PERIOD_MS` | `100` | controller tick, 10 Hz | code change |
| `VEL_MS` | `400` | each VEL's duration: a missed tick keeps moving, a dead Pi stops the car | code change |
| `CREEP_MM_S` | `130` |  | code change |
| `VMAX_MM_S` | `555` | the fast preset, the ESP32's clamp | code change |
| `ACCEL_MM_S2` | `400` |  | code change |
| `DECEL_MM_S2` | `400` |  | code change |
| `CREEP_TAIL_MM` | `60` | creep for at least this before the stopping point | code change |
| `LEAD_S` | `0.10` | stop this much travel early (one tick of latency), plus the coast | code change |
| `STEER_MM_S_PER_DEG` | `3.0` |  | code change |
| `STEER_MAX_FRAC` | `0.4` |  | code change |
| `SLOW_BEARING_DEG` | `25.0` | forward speed scales down with the bearing, to 35% at this | code change |
| `PIVOT_ENTER_DEG` | `20.0` |  | code change |
| `PIVOT_EXIT_DEG` | `8.0` |  | code change |
| `PIVOT_MM_S` | `130` |  | code change |
| `HANDOFF_GAP_MM` | `300` | the VEL stream ends here when the stand-off is closer (DOCK final) | code change |
| `ARRIVE_TOL_MM` | `20` |  | code change |
| `DOCK_MIN_MM` | `10` | less than this left at the handoff: arrived without the DOCK final | code change |
| `TOF_CHECK_MM` | `800` |  | code change |
| `TOF_CONE_DEG` | `12.0` |  | code change |
| `TOF_FRESH_MS` | `300` |  | code change |
| `TOF_AGREE_MM` | `100` |  | code change |
| `TOF_AGREE_FRAC` | `0.30` |  | code change |
| `LOST_SLOW_MS` | `300` |  | code change |
| `LOST_DECEL_MM_S2` | `1000` | easing down to creep once the tag is missing | code change |
| `LOST_MS` | `1000` |  | code change |
| `BLIND_MAX_MM` | `400` |  | code change |
| `BLIND_BEARING_DEG` | `5.0` |  | code change |
| `FACE_MAX_MM` | `800` | mount box: DOCK final from up to this far before the stand-off | code change |
| `FACE_TOL_MM` | `150` | the ToF face may read this much (or FACE_TOL_FRAC) beyond the camera's gap | code change |
| `FACE_TOL_FRAC` | `0.25` |  | code change |
| `FACE_EXTRA_MM` | `150` | a box face the ToF has confirmed: the UNTIL's encoder limit gets this much | code change |
| `TIMEOUT_MS` | `60000` |  | code change |
| `COAST_MM_S` | `[132, 162, 190, 219, 246, 275, 418, 556]` | stage 02 coast after brake | code change |
| `COAST_MM` | `[5, 6, 8, 9, 10, 12, 18, 25]` |  | code change |
| `FOV_HALF_DEG` | `45.0` | usable half-width (the lens sees 47 to 51 degrees each side) | code change |
| `NEAR_MM` | `290.0` | the camera sees no floor nearer than this (lens.MIN_GROUND_MM, with the pitch) | code change |
| `VFOV_UP_DEG` | `31.3` |  | code change |

## `pi/robot/pathfollow.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `PERIOD_S` | `0.1` | controller tick, as go_to_tag | code change |
| `WAYPOINTS_MAX` | `5` |  | code change |
| `SAMPLE_MM` | `10` | curve sample spacing | code change |
| `MIN_RADIUS_MM` | `250` | the follower's steering clamp; ARC's own limit is 300 | code change |
| `BEND_MIN_RADIUS_MM` | `350` | plan() refuses a sustained bend (over 200 mm of path) tighter than this | code change |
| `FIRST_MIN_MM` | `150` | first waypoint at least this far from the front | code change |
| `GAP_MIN_MM` | `150` | waypoints at least this far apart | code change |
| `REACH_MAX_MM` | `5000` | every waypoint within this of the car | code change |
| `PATH_MAX_MM` | `6000` |  | code change |
| `ARRIVE_MM` | `10` | plus the coast and one tick of travel | code change |
| `OFF_PATH_MM` | `300` |  | code change |
| `PIVOT_ENTER_DEG` | `45.0` |  | code change |
| `PIVOT_EXIT_DEG` | `6.0` |  | code change |
| `TIMEOUT_EXTRA_MS` | `10000` |  | code change |
| `CAR_REAR_MM` | `-car.REAR_FROM_AXLE_MM` | set B: the outline, rear axle frame, x -33 to the front, y +/- half width | code change |
| `PATH_RULE_EXTRA_MM` | `100` | the model's rule: the centre line half the width + this from every obstacle's | code change |
| `CLEAR_MIN_EXTRA_MM` | `80` | robotd refuses a path whose centre line comes within half the width + this | code change |
| `GUARD_EXTRA_MM` | `50` | robotd refuses a path whose centre line passes within half the width + this | code change |
| `OUTLINE_CLEAR_MM` | `80` | robotd refuses a path whose swept outline (the set's body, B 220 x 238, | code change |
| `OUTLINE_GUARD_MM` | `50` | the same for any ToF hit point (a backup, see GUARD_MM) | code change |
| `WATCH_MM` | `30` | while driving: a hit point this close to the outline over the next | code change |
| `WATCH_AHEAD_MM` | `700` | WATCH_AHEAD_MM of the curve (on two GRIDs in a row) stops it, why obstacle | code change |
| `WATCH_RANGE_MM` | `600` | only ToF readings nearer than this: a zone's sideways error is distance x | code change |
| `WATCH_HITS` | `2` |  | code change |
| `SWEEP_DT` | `0.1` |  | code change |

## `pi/robot/posefilter.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `FILTER_PERIOD_MS` | `200` | one sighting per tag per this reaches the filter (5 Hz; the vision loop runs at 10 Hz | code change |
| `STILL_MS` | `300` | encoders still (ST cmd 0, vl = vr = 0) this long after the last move ended | code change |
| `STILL_ST_AGE_MS` | `1500` | the ST that says so is at most this old (robotd polls STATUS every second when idle) | code change |
| `STILL_N` | `9` | median of the last this many still sightings (1.8 s at 5 Hz). 2026-10-27 run, car | code change |
| `STILL_MIN` | `5` | still: the median of 15 theta readings had sd 0.5 to 3.9 deg, single ones 4 to 12 | code change |
| `STILL_APPLY_MS` | `1000` | a stationary correction at most this often per tag (the old TAG_RESET_MS) | code change |
| `STILL_DEADBAND_MM` | `15` | a stationary correction smaller than this and STILL_DEADBAND_DEG is not sent | code change |
| `STILL_DEADBAND_DEG` | `1.0` | (the median moves a little every second; no point resending the same pose) | code change |
| `STILL_JUMP_MM` | `150` | still, a sighting this far in distance from the median, or STILL_JUMP_DEG in bearing, | code change |
| `STILL_JUMP_DEG` | `5.0` | means the view changed (the car was carried): start the median again. 2026-10-27, car | code change |
| `REJECT_MM` | `150` | moving: distance-and-bearing position this far from the pose is rejected. Expected | code change |
| `AGREE_N` | `3` | unless this many rejected ones in a row agree with each other | code change |
| `AGREE_MM` | `60` | within this of their median (then the pose is off, not the tag) | code change |
| `BLEND_K_MM` | `250` | alpha = BLEND_K_MM / distance: 0.25 at 1 m, 0.10 at 2.5 m, 0.0625 at 4 m. At 5 Hz half a | code change |
| `CAP_MM` | `25` | at most this much position per sighting (125 mm/s at 5 Hz; 2026-10-27's 313 mm jump | code change |
| `CAP_DEG` | `0.5` | at most this much heading per sighting | code change |
| `HEADING_MEDIAN_N` | `5` | heading correction from the median of the last this many tag-minus-pose headings | code change |
| `HEADING_REJECT_DEG` | `15` | a median further off than this is ignored (the theta flips span about +/-20 deg) | code change |
| `HEADING_ALPHA` | `{"encoder": 0.05, "gyro": 0.01}` | fraction of that median per sighting; a gyro drifts far less | code change |
| `HELD_MIN` | `3` | release() needs at least this many held sightings | code change |
| `HELD_LAST_N` | `7` | and uses the median of the last this many (the car's end of the path) | code change |
| `RELEASE_CAP_MM` | `100` | at most this much position at the end of a path (the stationary median does the rest) | code change |
| `RELEASE_CAP_DEG` | `3.0` | and this much heading | code change |
| `HELD_KEEP` | `100` | held sightings kept (20 s at 5 Hz) | code change |
| `ANCHOR_SPREAD_DEG` | `3.0` | the middle ANCHOR_N - 2 yaw readings within this (max - min). 1.63 m: 27 of 84 and 33 | code change |
| `ANCHOR_MAX_MM` | `2000` | camera to tag, for a tag of ANCHOR_REF_SIZE_MM. The yaw error grows with distance | code change |
| `ANCHOR_REF_SIZE_MM` | `162.6` | (simulated corner noise matched to the 1.63 m runs: sd 2.8 deg at 1.63 m, 3.8 at 2.0, | code change |
| `ANCHOR_SIZE_EXP` | `0.63` | 4.9 at 2.5, 5.9 at 3.1); at 2 m a 9-median stays within about 2.5 deg. A bigger tag | code change |
| `REANCHOR_DEG` | `3.0` | still, anchored, on the gyro, the window trusted: a median tag heading this far from | code change |
| `TURN_RATE_MAX_DEG_S` | `15.0` | moving: no correction while the gyro (ST gz) turns faster than this (why turning). | code change |
| `STILL_GZ_DEG_S` | `3.0` | still also needs the gyro still: a car turned by hand keeps its encoders still (run | code change |
| `ST_FRESH_MS` | `120` | robotd asks for a fresh ST before a POSE SET when its newest is older than this (idle, | code change |
| `MOVE_DEADBAND_MM` | `5` | moving: a correction under this and MOVE_DEADBAND_DEG is not sent (why moving_agrees): | code change |
| `MOVE_DEADBAND_DEG` | `0.3` | each POSE SET rewrites the ESP32's heading, so a 0 mm set is not free | code change |
| `ST_SAMPLE_LAG_MS` | `30` | an ST line (about 330 characters at 115200 baud, 29 ms) is sampled this long before | code change |
| `SET_LAND_MS` | `10` | a POSE SET is applied this long after robotd sends it (25 characters, the loop) | code change |
| `DEFAULTS` | `{` |  | code change |
| `GUARD_KEYS` | `("anchor_max_turn_deg", "anchor_max_jump_mm", "anchor_max_disagree_mm")` | TagPoseFilter's guard | code change |
| `LIMITS` | `{"anchor_max_turn_deg": (1, 45), "anchor_max_jump_mm": (20, 2000), "anchor_max_disagree_mm": (100, 4000),` |  | code change |
| `BOOLS` | `("live_anchors", "lift_watch")` |  | code change |
| `CHOICES` | `{"look_round_preset": ("creep", "slow")}` |  | code change |
| `WHYS` | `{` |  | code change |

## `pi/robot/liftwatch.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `GYRO_FRESH_MS` | `1500` | tof_gyro: the newest ST's gz counts this long (robotd polls STATUS every second) | code change |
| `TOF_REF_MS` | `1000` | tof_gyro: the ToF centre's reference is its median over this long before | code change |

## `pi/robot/approach.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `CAMERA_TO_TAG_MM` | `{1: (1700, 1600, 1800), 2: (1400, 1300)}` | per try | code change |
| `SPREAD_DEG` | `(0, 8, -8, 16, -16, 24, -24)` |  | code change |
| `APPROACH_MM` | `400` | the last segment, straight at the tag: the car stops facing it | code change |
| `DIRECT_MM` | `700` | a spot this near and about straight ahead: the one waypoint | code change |
| `DIRECT_DEG` | `10` |  | code change |
| `OBSTACLE_H_MM` | `300.0` | an obstacle's height when unknown: the ToF does not measure it (Part A's are 230) | code change |
| `OBSTACLE_DEPTH_MM` | `100.0` | behind a seen face (a tissue box is 90 deep) | code change |
| `VIEW_MARGIN_MM` | `40.0` | the ray must miss a footprint by this much | code change |
| `TARGET_MM` | `300.0` | an obstacle within this of the tag is the wall (or box) under it | code change |
| `PASS_MM` | `210 + 50` | a side waypoint: this far out from the obstacle's edge (the path rule 210, + 50) | code change |
| `SIDE_MARGIN_MM` | `60` | side waypoints this far before the near face and past the back | code change |
| `ROOM_CAP_MM` | `800.0` |  | code change |
| `CAMERA_AHEAD_MM` | `170.0` | rear axle to the lens (robot/tags.py) | code change |

## `pi/robot/obstacles.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `ZONE_DEG` | `7.5` |  | code change |
| `IGNORE_BOTTOM_ROWS` | `1` |  | code change |
| `FAR_MM` | `4000` |  | code change |
| `MAX_MM` | `2000` | nearer than this counts as an obstacle ahead (a zone is about 260 mm | code change |
| `EDGE_ZONES` | `0.25` | a cluster's edge: a quarter zone outside its outer columns' centres | code change |
| `AHEAD_DEG` | `5.0` | side: "ahead" within this of straight on, else "left" (bearing > 0) or "right" | code change |

## `pi/robot/tagloop.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `PERIOD_S` | `0.1` |  | code change |
| `FRAME_QUEUE` | `20` | frames waiting for the writer thread (2 s at 10 Hz); a full queue drops the frame | code change |
| `JPEG_QUALITY` | `85` |  | code change |

## `pi/mcp_server.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `OUTPUT_MAX` | `4000` |  | code change |
| `GOAL_TIMEOUT_S` | `90` | the behavior's own limit is 60 s, plus the final settle and reply | code change |
| `GO_HOME_TIMEOUT_S` | `330` | go_home (continuous, 2026-11-01): its own limit (go_home.yaml timeout_s, 180), the look | code change |
| `ACTIVITY_POST_S` | `0.5` | the voice adapter's activity post (status labels); never holds a tool up longer | code change |
| `DETAIL_MAX` | `2000` | the planner record's human-readable result detail is cut to this (outcome is not) | code change |
| `TOOLS` | `["get_status", "get_world_state", "list_landmarks", "capture_image", "stop", "speak", "drive", "turn",` |  | code change |

## `pi/voice_adapter.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `BODY_MAX` | `65536` |  | code change |
| `INPUT_MAX` | `4000` |  | code change |
| `OUTPUT_MAX` | `4000` |  | code change |
| `RUNS_KEEP` | `500` |  | code change |
| `RUN_TIMEOUT_S` | `600` | a run nobody completed within this fails with TIMEOUT_ERROR | code change |
| `ENTER_DELAY_S` | `0.3` | between typing the line and Enter, so the TUI takes it as one message | code change |
| `ROBOTD_POLL_S` | `0.5` | robotd's op activity is asked at most this often for the status labels | code change |
| `ROBOTD_POLL_TIMEOUT_S` | `0.5` | and never waited on longer: a poll answers with the last reading instead | code change |
| `FINISHED_KEEP` | `50` | finished activity tools kept per run (for its result label) | code change |
| `OUTCOME_KEYS` | `{"ok": bool, "error": str, "why": str, "kind": str, "arrived": bool, "complete": bool}` |  | code change |
| `REASONS` | `("arrived", "tier0", "stall", "tag_lost", "stopped", "timeout", "no_target", "error")` |  | code change |
| `MOVES` | `("go_home", "go_to_landmark", "follow_path", "turn", "arc", "drive")` |  | code change |
| `WHY_REASON` | `{"arrived": "arrived", "too_close": "arrived", "tier0": "tier0", "obstacle": "tier0", "blocked": "tier0",` |  | code change |
| `KIND_REASON` | `{"DONE": "arrived", "TIER0": "tier0", "STALL": "stall", "TIMEOUT": "timeout", "CANCELLED": "stopped"}` |  | code change |
| `REFUSAL_REASON` | `{"no_target_in_view": "no_target", "not_safe_to_move": "error", "motion_latched": "error",` |  | code change |

## `pi/tools/snap.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `JPEG_QUALITY` | `95` | high: the 640x360 frame should reach the VLM with no visible JPEG loss | code change |
| `HTTP_PORT` | `8090` | 8080 belongs to the voice adapter and calibrate_lens.py | code change |
| `WARMUP_S` | `1.0` | after opening, so auto exposure settles before the first frame is kept | code change |
| `FRAME_TIMEOUT_S` | `3.0` | no new camera frame for this long: the capture fails and the list does not move | code change |
| `FRESH_FRAMES` | `2` | a kept frame is at least this many frames newer than the button press | code change |
| `DISTANCES` | `{"05": "about 0.5 m from", "15": "about 1.5 m from", "30": "3 m or more from"}` |  | code change |

## `pi/robot/teleop.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `SPEEDS` | `{"creep": 130, "slow": 275, "med": 420}` | docs/protocol.md presets the page offers (fast is not) | code change |
| `BACK_CAP_MM` | `150` | docs/protocol.md: the ESP32's backward cap per command | code change |
| `CHOICES` | `{"speed_default": tuple(SPEEDS), "back_preset": ("creep", "slow"), "release_stop": ("brake", "stop")}` |  | code change |
| `LIMITS` | `{` | (lowest, highest) allowed for numbers: never weaker than the safety invariants (CLAUDE.md) | code change |
| `DEFAULTS` | `{` |  | code change |
| `BACK_SETTLE_S` | `0.3` | stopped for a back-up: wait this long before the DRIVE starts | code change |

## `pi/robot/camera.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `STALL_MS` | `1000` | no new frame for this long is a stall (robotd logs camera_stall, status says so) | code change |
| `REOPEN_EVERY_S` | `3.0` | while it lasts, robotd asks for a reopen at most this often | code change |
| `READ_TIMEOUT_MS` | `700` | CAP_PROP_READ_TIMEOUT_MSEC: a blocked read() gives up after this | code change |
| `REOPEN_PAUSE_S` | `0.5` | between the release and the new open (the driver lets the device go) | code change |

## `pi/robot/pihealth.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `POLL_S` | `5.0` | robotd reads the temperature, throttle flags and 5 V input this often (health line, pi_power on a change) | code change |

## `pi/robot/voice.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `SPEECH_QUEUE` | `4` |  | code change |
| `REPEAT_S` | `5.0` | the same phrase key at most once in this long (Tier 0 bursts) | code change |
| `SYNTH_TIMEOUT_S` | `10.0` |  | code change |
| `PLAY_TIMEOUT_S` | `15.0` |  | code change |
| `QUIET_GO_HOME` | `("behavior_end", "dock_start", "dock_done", "dock_failed")` |  | code change |
| `QUIET_BEHAVIORS` | `("scan_360", "approach_object", "find_ball", "look_round")` | look_round: the request's own words | code change |
| `TUNE` | `([(0, .15), (4, .15), (7, .15), (12, .22), (None, .05),` |  | code change |
| `CHIME_LEVEL` | `0.3` | of full scale, before the mixer | code change |
| `CHIME_RATE` | `22050` |  | code change |
| `EFFECT_KEYS` | `("pitch_semitones", "ring_hz", "ring_mix", "metal_ms", "metal_feedback")` |  | code change |
| `VOLUME_CONTROLS` | `("PCM", "Speaker", "Master", "Headphone")` |  | code change |
| `QUIET_START_HOUR` | `21` | local Pi time | code change |
| `QUIET_END_HOUR` | `8` | local Pi time | code change |
| `QUIET_VOLUME` | `15` | maximum playback volume during quiet hours | code change |
| `DEFAULT_VOLUME` | `80` | percent; the speaker comes back low (40%) after reboots and replugs | code change |

## `pi/tools/joystick.py` (module constants)

| Name | Value | What it does | Takes effect |
|---|---|---|---|
| `HTTP_PORT` | `8092` | 8080 the voice adapter, 8090 snap.py, 8091 tagcheck.py | code change |
| `STICK_HZ` | `15` | the page sends the stick this often while driving (robotd's dead-man is in teleop.yaml) | code change |
| `LINK_OK_MS` | `500` | the page's link light is green while robotd answered within this long | code change |
| `REQUEST_TIMEOUT_MS` | `1000` | the page gives up on one request after this long | code change |
| `STATE_POLL_MS` | `500` | not driving: the page asks for the state this often | code change |
| `CAMERA_FPS` | `8` | camera view: frames a second at most (each about 1.7 ms to encode on the Pi 5) | code change |
| `CAMERA_WIDTH` | `480` | ...this wide (16:9), about 17 KB each | code change |
| `CAMERA_QUALITY` | `60` |  | code change |
| `ROBOTD_TIMEOUT_S` | `3.0` | one robotd call (teleop_start may stop another session first) | code change |
| `FINISH_TIMEOUT_S` | `30.0` | mapping_finish builds the graph and the map image | code change |
| `MAP_POLL_MS` | `1000` | the mapping row's state, this often | code change |
