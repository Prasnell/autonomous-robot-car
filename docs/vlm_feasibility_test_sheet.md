# VLM feasibility test sheet (stage 1 of the semantic find-the-ball plan)

Purpose: check whether a VLM recognizes rooms and landmarks from the low camera (about 11 cm) vs raised (about 35 cm,
car on a box). This decides whether a second, higher camera is added.

Tool: `pi/tools/snap.py`. Frame list: `docs/snap_frames_example.txt` (14 names, in shooting order, the default
for `--serve`; an example for a house with a living room, hallway, bedroom and kitchen: write your own and pass it
with `--list FILE`). Branch `semantic`. The car never moves in this test: snap.py opens the
camera only, never the serial port.

The minimal set: each room view is also that room's far frame, a "-15" frame is the mid frame for one landmark, and
there are no close-ups. Shot in the evening under the normal room lights, the worst case. Daylight re-shoots only for
the frames that fail.

## Setup card

```
Room:   living room, hallway, family area, kitchen; carried by hand. No driving, so the hardwood-only rule does not
        apply; the car stands still on the floor (or on the box) for each frame. Clear area: only room to stand the car.
Props:  a box that puts the lens at about 35 cm, a tape measure, the phone. Nothing is added to the rooms.
        Landmarks: piano and coffee table (living room), island (kitchen).
Power:  motors off (LiPo off). robotd not running. Pi on the power bank, no cables. Changing the Pi's supply means
        sudo shutdown now first. Nothing in this test plays sound.
Light:  evening, the normal room lights on, curtains as usual. Same lights for every frame.
Model:  one VLM model for every frame. Note its name with the results.

Where the car stands:

  -room frames: from a corner or doorway of that zone, facing into it, as much of the zone in view as possible.

        +--------------------------+
        |[car]                     |
        |    \                     |
        |     `-->   the zone      |   the car in a corner (or a doorway), facing across the zone
        |                          |
        +--------------------------+

  -15 frames: about 1.5 m from the landmark, camera pointed straight at it.

        [car]------------>  piano / coffee table / island
             about 1.5 m (camera lens to the landmark's front)

Frame names: L = low, car on the floor. H = raised, car on the box. Within a room, take the L frames, put the car on
the box at the same spot(s), take the H frames: the box moves once per room. The page shows a CHANGE banner at every
height switch.

SESSION ORDER
  0. demo_down; measure lens heights; start the page in tmux      robotd stopped, Pi on the power bank
  1. living room: L-livingroom-room, L-piano-15, L-coffeetable-15
     CHANGE: car on the box
     H-livingroom-room, H-piano-15, H-coffeetable-15
     CHANGE: car on the floor
  2. hallway: L-hallway-room, CHANGE box, H-hallway-room
  3. family area: L-familyarea-room, CHANGE box, H-familyarea-room
  4. kitchen: L-kitchen-room, L-island-15, CHANGE box, H-kitchen-room, H-island-15, then Finish
  5. scp to the Mac, then the VLM chat                            no car
  6. (only if frames failed) daylight re-shoot of those frames    another day
```

| Step | Car | Moves | Pi power | Props | What is measured, from where to where | Pass mark | Time |
|---|---|---|---|---|---|---|---|
| 0 preflight | anywhere | no | power bank | tape | lens height above the floor, car on the floor and car on the box: use these two heights in the prompt if they differ from 11 and 35 cm | the phone page shows L-livingroom-room, 0 / 14 | 3 min |
| 1 living room | floor, then box | no, carried | power bank | box, tape | 6 frames; the phone shows each one: the zone or landmark in frame, not blurred | 6 / 14 | 5 min |
| 2 hallway | floor, then box | no, carried | power bank | box | 2 frames | 8 / 14 | 1 min |
| 3 family area | floor, then box | no, carried | power bank | box | 2 frames | 10 / 14 | 1 min |
| 4 kitchen | floor, then box | no, carried | power bank | box, tape | 4 frames, then Finish | 14 / 14, Finish shows the scp command | 4 min |
| 5 VLM | none | no | none | laptop | the prompt below, one frame per chat turn, the same model | every frame answered | 20 min |
| 6 daylight re-shoot | as the failed frames | no, carried | power bank | box, tape | only the frames that failed, same spots, daylight | the same questions, answered again | as needed |

About 15 minutes of capture.

## Running it

```
pi/tools/demo_down.sh                                 # robotd must not hold the camera
tmux new -s snap                                      # the page survives a dropped SSH link
python3 pi/tools/snap.py --serve                      # the 14-frame list; prints the URL for the phone
```

Capture saves the frame and moves on, Retake overwrites the last frame, Skip moves on with nothing saved, Back returns
one frame. Finish writes the .tar.gz; capturing more afterwards is fine, tap Finish again. Ctrl+C stops the page and
writes the archive too. After a restart, `python3 pi/tools/snap.py --serve --resume` carries on in the same folder,
on the first frame missing.

Daylight re-shoot (step 6), into its own folder so tonight's frames stay as they are:

```
python3 pi/tools/snap.py L-piano-15                   # the first failed frame: a new session folder
python3 pi/tools/snap.py --resume H-island-15         # each further failed frame, into that folder
python3 pi/tools/snap.py --finish
```

## Prompt per frame

> This photo is from a small robot's camera, about [11 / 35] cm above the floor, inside a house.
> 1. Which room is this?
> 2. List the furniture and landmarks you can see.
> 3. Is there a [landmark] in this image? Answer yes or no, and say where in the image.

Room frames ("-room"): questions 1 and 2 only. "-15" frames: all three.

## Decision

- Keep one low camera if the low set gets all 4 rooms right and names the piano, the coffee table and the island in
  question 2, from their -15 frame or from a room view.
- Add a higher camera if low fails but raised passes.
- If both fail, check resolution (the frames are 640x360), distortion or lighting before buying anything.
- Frames that fail tonight get a daylight re-shoot (step 6), to tell lighting from height.
