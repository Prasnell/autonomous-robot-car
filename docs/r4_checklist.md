# R4: voice remote test (2026-10-25)

The first test of the voice remote against the car. Wheels up for every step that can move the car. E-stop in
hand. Commands are also in docs/cheatsheet.md ("Demo and voice remote test").

## Before you start

- [ ] **Transport.** docs/voice-api.md open item 1: the adapter is plain HTTP. The remote's firmware must call
      `http://<Pi IP>:8080`. If it still insists on HTTPS with the pinned root certificate, it cannot reach the
      adapter; stop here and tell me.
- [ ] Nothing else holds the ESP32 port: no s06_floor.py, record.py, link_test.py or robotd in another terminal.
- [ ] ESP32 on (LM2596 display above 10.5 V), Pi to ESP32 wires in, camera and USB speaker plugged in.
- [ ] Car on its stand, wheels up. Test tag 10 in your hand (or on a box you can slide), about 1.5 m in front of
      the camera, facing it. Wheels up the car never gets closer, so you move the tag, as in the go_to_tag test sheet.

## 1. Start everything (Pi)

```
cd ~/llm-robot-car && git pull
pi/tools/demo_up.sh --max-speed 275
```

- [ ] It ends with `demo_up: OK`. If not, it names the step that failed and what to do; fix that and run it again.
- [ ] Note the IP and MAC it prints. On the router, reserve that IP for that MAC (once). If the MAC line says
      "NOT the card's own address", tell me before reserving.
- [ ] The token is in the file it names (`~/robot_state/voice_token`). Put it into the remote's config from the
      Pi's terminal; never paste it into a chat or a commit.
- [ ] The speaker said "Remote mode. Ready."
- [ ] Second terminal: `tail -f ~/runs/<run_id>/robotd.log` (demo_up prints the path). Optional third:
      `tmux attach -t car` to watch the strategist (Ctrl+B then D to leave).

## 2. Health check (remote)

- [ ] Boot the remote. Its auth check (a GET) succeeds. On the Pi, the newest lines of
      `~/robot_state/voice_adapter.log` show the GET with status 200.
- [ ] If the remote reports an auth failure, read the status in that log line: 401 means the token is wrong;
      503 means the token is fine but the strategist session is down (`pi/tools/demo_status.sh`).

## 3. A question that needs no motion (remote)

Ask: "What can you see?" (or "Where are you?")

- [ ] The remote reads out a short answer within about 30 s. It should mention the home tag in view.
- [ ] The wheels did not move. `voice_adapter.log`: one `POST /v1/runs` 202, a GET every 5 s, then `event=complete`.
- [ ] If the remote retried the POST, the log shows a second 202 for the same key and the strategist got the task once.

## 4. Long-press stop, wheels up (remote)

Tag 10 at about 1.5 m, straight ahead. Ask: "Go home". As soon as the wheels spin, long-press the stop button.

- [ ] The wheels stop within about half a second of the press.
- [ ] `voice_adapter.log`: `POST /stop` status 200 and `event=stop stopped=1 ... interrupted=<run id>`.
- [ ] `controller.log`: `go_home event=end why=stopped`.
- [ ] The remote shows the run as interrupted (its next poll) and does not read out a result for it.
- [ ] Afterwards `pi/tools/demo_status.sh` shows robotd in REMOTE, not latched, and all three up.

## 5. "Go home", wheels up (remote)

Tag 10 at about 1.5 m, straight ahead. Ask: "Go home". When the wheels spin, bring the tag slowly toward the car,
to about 35 cm in front of the camera, and hold it there.

- [ ] The car's speaker says "Heading home." once, at the start, and nothing else unless something goes wrong
      (an obstacle or a fault is always announced).
- [ ] Wheels slow to creep as the tag comes in, then the blind finish: about 2 s at creep and a stop.
- [ ] The remote reads out a short sentence that it is home (`controller.log`: `go_home event=end why=arrived`).
- [ ] The car's voice and the remote's never talk over each other.
- [ ] If you leave the tag at 1.5 m instead, the run ends after 60 s with `why=timeout` and the remote reads out
      a short failure in plain words. That is also a pass for the voice path; arriving for real is for the floor.

## 6. Finish (Pi)

```
pi/tools/demo_down.sh
```

- [ ] It ends with `robotd: shut down clean`. The speaker says "Shutting down."
- [ ] Send me: the robotd run ID, anything odd, and for any failed step the time it happened. I will read the logs
      fresh.
