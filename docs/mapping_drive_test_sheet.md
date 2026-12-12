# Mapping drive: floor test sheet (semantic stage 4, 2026-11-12)

What is tested: one manual drive through the house with the phone joystick while robotd records (the trail, every tag
sighting, driving frames, the Wi-Fi signal) and takes about 12 panoramas, then Finish mapping builds the house graph
(docs/house-graph.md): the places, the trail between them, the anchors' positions learned from their sightings, the
loop closure at tag 10, and the map image. The joystick itself is stage 3 (docs/joystick_test_sheet.md).

Panorama here: the car stops, pivots to six headings (0, 60 ... 300 in the home frame when the heading is anchored;
from its start heading otherwise, marked relative) and takes a still frame at each. Touch the stick or tap STOP to
cancel it: nothing is kept unless all six frames were taken. About 10 s each.

No wheels-up step: nothing new runs on the ESP32 (the panorama is TURN, STOP and STATUS, floor-proven on fw
2.4.1-gyro), and the pivots' headings only mean something on the floor. The fake covered the logic
(`python3 pi/test_mapping.py`).

## Setup card

| | |
|---|---|
| Room | the whole route: living room, hallway, family area (hardwood), kitchen round the island (tile, a hard floor). Never carpet: no rugs on the route, roll them back |
| Area | the route clear at the car's height; the island loop 3 to 4 ft wide as it is; each panorama spot needs about 40 cm clear all round (the page refuses a panorama with something under the pivot clearance ahead) |
| Props | none to place. Tags on their walls: 10 (home, living room wall opposite the piano), 11 (living room front wall, faces the hallway), 12 (family area wall by the couch, faces the hallway), 13 (kitchen island face toward the dining table). Lights on, as in the evening runs. Small tape marks at the 12 spots below help you come back to them next time |
| Car | wheel set B, fw 2.4.1-gyro; on the floor throughout |
| Pi power | the power bank for the whole drive (no cable). Fully charged: the drive is 20 to 30 min |
| Phone | home Wi-Fi, brightness up, auto-lock off; the page at the URL demo_up prints |
| robotd | `demo_up.sh --joystick --max-speed 420` (test tags: tag 10 plays home). Add `--quiet` from 21:00 to 08:00 |
| Hand | E-stop in your other hand; the page's STOP under your thumb |

```
   LIVING ROOM (hardwood)                           HALLWAY                    FAMILY AREA (hardwood)
   +---------------------------------------+     +------------+     +-----------------------------------+
   | [10] home, on the wall                |     |            |     |  stairs         [12] on the wall  |
   |   1 S  car 1.2 m out, facing [10]     |     | 5 top      |     |  8 foot of the     by the couch,  |
   |                                       |=====|            |=====|    stairs, facing  faces the      |
   |          2 centre        3 piano      |     | 6 bottom   |     |    [12] head-on    hallway        |
   |                                       |     |            |     |  7 centre   9 beside the couch   |
   | [11] front wall, faces the hallway    |     +------------+     +-----------------+-----------------+
   +---------------------------------------+                                          |
                                                                     KITCHEN (tile)   |
                                                    dining table     +----------------+
                                                       10 dining side, facing [13]
                                                    +--------[13]--------+
                                                    |      island        | 11, 12, 13: the other three sides
                                                    +--------------------+   (loop 3 to 4 ft wide)

   Route: S (in front of [10]) -> living room -> hallway -> family area -> round the island -> back the same way -> S
   Numbers: the suggested panorama spots, in route order (distances are yours: note them the first time)
```

Suggested panorama spots (about 12; at least 10 must complete):

| # | Spot | Why |
|---|---|---|
| 1 | in front of tag 10, about 1.2 m out (S) | the start: home anchored, the loop's first visit |
| 2 | living room centre | the room's middle view |
| 3 | beside the piano | a fixed landmark for stage 6 |
| 4 | (optional) 1.5 m in front of tag 11, facing it | tag 11 close in every frame that faces it |
| 5 | top of the hallway | the doorway views both ways |
| 6 | bottom of the hallway | |
| 7 | family area centre | |
| 8 | the foot of the stairs, facing tag 12 | tag 12 head-on |
| 9 | beside the couch | a fixed landmark |
| 10 | the dining side of the island, facing tag 13 | tag 13 head-on |
| 11, 12, 13 | the other three sides of the island | the kitchen from all round; the tight loop |

Anchor passes (so each anchor's position can be learned: docs/house-graph.md, Anchor positions). For each: drive
straight at the tag along its normal (head-on, the tag in the middle of the camera view) from about 2.5 m to about 1 m,
at slow, stop, stand still 2 s, then pivot away. Sightings near the tag and soon after the car last saw tag 10 count
most, so:

- tag 11: right after the start, before leaving the living room (the dead reckoning is fresh)
- tag 12: arriving in the family area, from the hallway side (with spot 8)
- tag 13: arriving at the dining side of the island (with spot 10)
- on the way back, pass 12 and 11 head-on again: more sightings, and the checker sees whether the two passes agree

## Commands

```
pi/tools/demo_up.sh --joystick --max-speed 420 --quiet   # prints the joystick URL; --quiet in quiet hours
python3 pi/tools/robotctl.py mapping_state               # what the mapping row shows
python3 pi/tools/robotctl.py stop                        # any time
python3 pi/tools/check_s4_mapping.py                     # after Finish: PASS or FAIL per criterion, newest session
python3 pi/tools/map_session.py report ~/maps/<id>       # the Finish report again
pi/tools/demo_down.sh
```

## Steps

One physical setup (the house as it is): do them in this order. Fake values are from `pi/test_mapping.py` (fake ESP32,
set B turn factors, simulated tags; fake physics, not the car's).

| # | Setup | Moves | Measure | Pass mark | Fake |
|---|---|---|---|---|---|
| 0 | CHANGE: Pi on the power bank. Car at S, facing tag 10 about 1.2 m out, still | none | demo_up prints OK and the URL; open the page. The link light, the ToF, the camera | link light green, round trip under 100 ms; the camera shows tag 10 | page served |
| 1 | car at S | Start driving, centre the stick once. Stand still about 3 s | the mapping row (after step 2) says "heading anchored"; `robotctl.py status` pose src tag0 | anchored within about 5 s of standing still (the pose filter's still window) | anchored by tag_seen |
| 2 | car at S | tap Start mapping | the mapping row: session id, minutes, metres, places, heading, Wi-Fi dBm | the row counts up; heading anchored | session folder made |
| 3 | car at S | Panorama here (spot 1). Hands off the stick | the page: Panorama p01: 1/6 ... 6/6, then six thumbnails; the car back near where it started | kept, six thumbnails, worst heading error under 5 deg (the note says it); the car pivots in place (no creeping off the spot) | 6 frames in 8.4 s, worst 2.0 deg |
| 4 | car at S | tag 11 pass (above), then spots 2 and 3 (and 4 if you like) | each panorama's note | each kept | |
| 5 | car anywhere in the living room | Panorama here, and after 2 frames touch the stick. Then another, and after 2 frames tap STOP; Start driving again | the note: cancelled (stick), then (stopped) | the car stops at once each time; nothing kept (the place count does not rise); Start driving works again and the mapping row is still counting | stick: stopped within 8 deg; STOP: session ended, nothing kept |
| 6 | the hallway | spots 5 and 6 | each kept; the Wi-Fi dBm in the mapping row as you go | kept | |
| 7 | the family area | tag 12 pass, spots 7, 8, 9 | | kept | |
| 8 | the kitchen | tag 13 pass, spot 10, then round the island with spots 11, 12, 13 | how the island loop went (stops you did not ask for) | kept; the loop driven without a touch | |
| 9 | back the same way | tag 12 and tag 11 passes again; back to S, facing tag 10 about 1.2 m out; stand still 3 s | | the car sees tag 10 again (the page's camera) | |
| 10 | car at S | Finish mapping (confirm) | the report under the buttons: places, metres, each anchor (position, facing, spread, WRITTEN or why not), the loop closure, the map image | the report and map appear within a few seconds; the map's trail looks like the route; the places sit where you took them | 147 mm reported for 150 knocked off |
| 11 | car at S | End on the page; `check_s4_mapping.py` | the checker | ALL PASS: at least 10 panoramas, every heading within 5 deg, no trail gap over 1 s, tags 10 to 13 all seen, each anchor's spread within the limits, the loop closure reported | ALL PASS (test criteria) |

If an anchor fails on its spread or sightings, the report says why ("drive past it head-on, nearer", "position spread
... over ..."): do its pass again in a new session, or write down its numbers. Nothing reaches map.json unless it
passed. An anchor already taped (map.json source measured) is not replaced: `map_session.py build <session>
--write-tags all` with robotd running does that on purpose.

## Logs

- The session folder `~/maps/<id>/`: session.json (the report), trail.jsonl, sightings.jsonl, wifi.jsonl, frames/,
  panoramas/<place>/, places.jsonl, house_graph.json, map.png (docs/house-graph.md).
- The run folder: controller.log `panorama` and `teleop` lines; robotd.log `panorama`, `mapping_start`,
  `mapping_finish`, `pose_reset`, `teleop_stop` (docs/logging.md).
- `~/robot_state/house_graph.json`: the graph, version + 1 per Finish.
