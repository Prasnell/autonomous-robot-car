#!/usr/bin/env python3
"""Phone joystick: drive the car by hand from a phone page (semantic stage 3, docs/joystick_test_sheet.md).

The page talks to this server, and this server only to robotd's control socket (docs/control.md, the teleop ops):
robotd stays the only process that reaches the ESP32, and robotd does the driving (robot/teleop.py). This file never
opens the serial port or the camera. Run it alongside robotd (demo_up.sh --joystick starts both).

The page: a stick (release = stop), a big STOP (robotd's stop op, as the voice remote's), the speed (creep, slow,
med, capped by robotd --max-speed), the ToF (left, centre, right) against Tier 0's threshold, Tier 0 events, a link
light, and the camera at CAMERA_FPS (on from the start, the Camera button turns it off; its delay in the corner).
It streams the stick at STICK_HZ; robotd stops the car if no update arrives for teleop.yaml deadman_ms (Wi-Fi gone,
phone locked, page hidden or closed). Hiding or closing the page also sends a release at once. The camera has its own
requests and its own robotd connection: driving never waits for it.

The page fits one phone screen in portrait (camera with the ToF over it, the note, speed, the mapping row, the stick
beside STOP, Start and End); the panorama thumbnails, the mapping report and the help scroll below. It does not zoom
(2026-11-13: iOS Safari zoomed in on stick and button touches and could not get back): the viewport tag, touch-action
on the controls, Safari's gesture events stopped, a second tap within 300 ms stopped (a swallowed button click is
replayed), no long-press menu; STOP acts on the touch itself. If it is zoomed anyway, a Reset view button appears.

Usage:
  python3 pi/tools/joystick.py --serve                    # http://<pi>:8092, robotd from demo_up.sh
  python3 pi/tools/joystick.py --serve --http-port 8093   # another port
  python3 pi/tools/joystick.py --serve --state-dir /tmp/x # the robotd whose socket is /tmp/x/robotd.sock (tests)

Mapping (semantic stage 4, docs/mapping_drive_test_sheet.md): Start mapping / Finish mapping run robotd's recorder
(mapping_start, mapping_finish). Stage 5 (docs/map_validation_test_sheet.md): the chooser beside it picks the kind,
Full map, Anchor pass or Check drive; finishing a full map when the house graph holds another session's places asks
before replacing them (Cancel keeps the graph, the session stays on disk); Panorama here (teleop_panorama) pivots to six headings and takes a still frame at
each; touching the stick or STOP cancels it. The page shows the progress, then the six thumbnails; after Finish, the
map image and the report. Those pictures are files in robotd's session folder, which this server reads (only .jpg
and .png inside the folder robotd names).

No password: use it on the home Wi-Fi only. One page drives at a time (another page can Take over).
"""

import argparse
import base64
import json
import signal
import socket
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot.control import SOCKET_NAME, Client  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

HTTP_PORT = 8092                # 8080 the voice adapter, 8090 snap.py, 8091 tagcheck.py
STICK_HZ = 15                   # the page sends the stick this often while driving (robotd's dead-man is in teleop.yaml)
LINK_OK_MS = 500                # the page's link light is green while robotd answered within this long
REQUEST_TIMEOUT_MS = 1000       # the page gives up on one request after this long
STATE_POLL_MS = 500             # not driving: the page asks for the state this often
CAMERA_FPS = 8                  # camera view: frames a second at most (each about 1.7 ms to encode on the Pi 5)
CAMERA_WIDTH = 480              # ...this wide (16:9), about 17 KB each
CAMERA_QUALITY = 60
ROBOTD_TIMEOUT_S = 3.0          # one robotd call (teleop_start may stop another session first)
FINISH_TIMEOUT_S = 30.0         # mapping_finish builds the graph and the map image
MAP_POLL_MS = 1000              # the mapping row's state, this often


def lan_ip():
    """This Pi's address on the network with the default route; no packet is sent."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))
            return s.getsockname()[0]
        except OSError:
            return None


VIEWPORT = "width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover"
PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="__VIEWPORT__">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="format-detection" content="telephone=no">
<title>Joystick</title>
<style>
:root { color-scheme: dark; --bg: #15181c; --panel: #222830; --text: #eef1f4; --dim: #a9b3bd; --ok: #2f8f57;
        --warn: #d9a521; --bad: #c4362e; --accent: #2a5d8f; }
* { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
/* No zoom (iOS Safari ignores user-scalable=no): manipulation allows a pan but no double-tap or pinch zoom; the
   controls take every touch themselves (none). No text selection, no long-press menu anywhere. */
html { touch-action: manipulation; -webkit-text-size-adjust: 100%; text-size-adjust: 100%; overscroll-behavior: none; }
body { margin: 0 auto; max-width: 520px; background: var(--bg); color: var(--text); font: 15px/1.3 system-ui, sans-serif;
       user-select: none; -webkit-user-select: none; -webkit-touch-callout: none; overscroll-behavior: none; }
button, #pad, #bar, #tof { touch-action: none; -webkit-touch-callout: none; user-select: none; -webkit-user-select: none; }
img { -webkit-touch-callout: none; -webkit-user-drag: none; user-select: none; }
/* The driving screen fits one screen (svh: the height with Safari's bars showing); the rest scrolls below it. */
#screen { height: 100vh; height: 100svh; display: flex; flex-direction: column; gap: 6px; padding: 6px 12px; }
#bar { display: flex; gap: 6px; align-items: center; flex: none; }
.pill { padding: 4px 9px; border-radius: 999px; font-weight: 700; font-size: 13px; background: var(--panel); white-space: nowrap; }
#link.ok { background: var(--ok); } #link.bad { background: var(--bad); }
#mode { flex: 1; text-align: center; overflow: hidden; text-overflow: ellipsis; }
#camBtn { border: 0; color: var(--text); background: var(--panel); border-radius: 999px; padding: 4px 11px; font: 700 13px system-ui; }
#camBtn.on { background: var(--accent); }
#camBox { position: relative; flex: none; width: min(100%, calc(30svh * 16 / 9)); margin: 0 auto; }
#cam { width: 100%; aspect-ratio: 16 / 9; background: #000; border-radius: 8px; display: block; object-fit: contain; }
#camLag { position: absolute; top: 4px; right: 4px; font-size: 12px; padding: 1px 6px; border-radius: 6px; background: #000a; color: var(--dim); }
#camLag.stall { color: #fff; background: #b3261ecc; }
#tof { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 6px; }
#camBox.on #tof { position: absolute; left: 6px; right: 6px; bottom: 6px; }
#camBox.on .z { background: #222830cc; }
.z { background: var(--panel); border-radius: 8px; text-align: center; padding: 2px 0; }
.z b { font-size: 19px; } .z span { color: var(--dim); font-size: 11px; margin-left: 4px; }
.z.near, #camBox.on .z.near { background: var(--warn); color: #15181c; } .z.near span { color: #15181c; }
.z.t0, #camBox.on .z.t0 { background: var(--bad); }
#note { flex: none; height: 2.7em; overflow: hidden; padding: 3px 9px; border-radius: 8px; background: var(--panel); font-weight: 600; font-size: 14px; }
#note.bad { background: var(--bad); } #note.warn { background: var(--warn); color: #15181c; }
#speed { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 6px; flex: none; }
#speed button { height: 40px; border: 0; border-radius: 10px; background: var(--panel); color: var(--text); font: 600 15px system-ui; }
#speed button.sel { background: var(--accent); }
#speed button small { font-weight: 400; color: var(--dim); font-size: 11px; margin-left: 4px; }
#maprow { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; flex: none; }
#maprow button { height: 40px; border: 0; border-radius: 10px; font: 700 15px system-ui; color: var(--text); background: #39424c; }
#maprow #mapBtn.on { background: var(--accent); }
#maprow #panoBtn { background: #6a4fa8; }
#mapKind { height: 40px; border: 0; border-radius: 10px; background: #39424c; color: var(--text); font: 600 16px system-ui;
           padding: 0 8px; min-width: 0; }   /* 16px: iOS zooms on a smaller focused field */
button:disabled { opacity: .35; }
#mapinfo { color: var(--dim); font-size: 12px; height: 1.3em; overflow: hidden; white-space: nowrap; text-overflow: ellipsis; flex: none; }
#drive { flex: 1; min-height: 120px; display: grid; grid-template-columns: 1fr 108px; gap: 8px; }
#padWrap { container-type: size; display: flex; align-items: center; justify-content: center; min-width: 0; min-height: 0; }
#pad { position: relative; width: min(100cqw, 100cqh); height: min(100cqw, 100cqh); border-radius: 50%; background: var(--panel); }
#pad.off { opacity: .35; }
#pad svg { position: absolute; inset: 0; width: 100%; height: 100%; }
#knob { position: absolute; width: 30%; height: 30%; left: 35%; top: 35%; border-radius: 50%; background: #dfe5ea;
        box-shadow: 0 2px 8px #0008; pointer-events: none; }
#side { display: grid; grid-template-rows: 2fr 1fr 1fr; gap: 6px; min-height: 0; }
#side button { border: 0; border-radius: 12px; font: 700 16px system-ui; color: var(--text); background: var(--ok); min-height: 0; }
#side #stop { background: var(--bad); color: #fff; font: 800 24px system-ui; letter-spacing: 1px; }
#side #end { background: #39424c; }
#below { padding: 8px 12px 24px; }
#thumbs { display: grid; grid-template-columns: repeat(6, 1fr); gap: 3px; margin-bottom: 8px; }
#thumbs img { width: 100%; aspect-ratio: 16 / 9; object-fit: cover; border-radius: 4px; background: #000; }
#report { background: var(--panel); border-radius: 8px; padding: 8px 10px; margin-bottom: 8px; font-size: 13px; white-space: pre-wrap; }
#report img { width: 100%; border-radius: 6px; margin-top: 6px; background: #fff; }
#help { color: var(--dim); font-size: 13px; }
#resetView { position: fixed; left: 0; top: 0; z-index: 10; transform-origin: 0 0; border: 0; border-radius: 10px;
             padding: 10px 14px; background: var(--warn); color: #15181c; font: 800 16px system-ui; box-shadow: 0 2px 10px #000a; }
[hidden] { display: none !important; }
</style></head><body>
<div id="screen">
<div id="bar"><span class="pill bad" id="link">NO LINK</span><span class="pill" id="mode">-</span>
<button id="camBtn" class="on">Camera</button></div>
<div id="camBox" class="on"><img id="cam" alt="camera view"><span id="camLag"></span>
<div id="tof"><div class="z" id="zl"><b>-</b><span>left</span></div><div class="z" id="zc"><b>-</b><span>centre</span></div>
<div class="z" id="zr"><b>-</b><span>right</span></div></div></div>
<div id="note">Starting...</div>
<div id="speed"></div>
<div id="maprow"><button id="mapBtn">Start mapping</button><button id="panoBtn" disabled hidden>Panorama here</button>
<select id="mapKind" aria-label="what to record"><option value="map">Full map</option><option value="anchors">Anchor pass</option>
<option value="check">Check drive</option></select></div>
<div id="mapinfo"></div>
<div id="drive"><div id="padWrap"><div id="pad" class="off"><svg viewBox="-100 -100 200 200" id="sect"></svg><div id="knob"></div></div></div>
<div id="side"><button id="stop">STOP</button><button id="start">Start driving</button><button id="end" disabled>End</button></div></div>
</div>
<div id="below"><div id="thumbs" hidden></div><div id="report" hidden></div><div id="help"></div></div>
<button id="resetView" hidden>Reset view</button>
<script>
const CFG = __CFG__;
const $ = id => document.getElementById(id);
let owner = null;
try { owner = sessionStorage.getItem("jsOwner"); } catch (e) {}
if (!owner) { owner = Math.random().toString(36).slice(2, 12); try { sessionStorage.setItem("jsOwner", owner); } catch (e) {} }
let st = null, active = false, mine = false, seq = 0, inflight = false, lastOk = 0, rtt = null, err = "";
let stick = {x: 0, y: 0}, held = false, speed = null, camOn = true, camBusy = false, camUrl = null, lastPoll = 0, wake = null;
const camLags = [];                       // the newest camera delays (frame time to shown), ms
window.camStats = {frames: 0, lag_ms: null, lags: camLags};
window.zoomGuard = {gestures: 0, pinch_moves: 0, double_taps: 0, replayed: 0, dblclicks: 0, menus: 0};
let lastTier0Seen = null, sectorsDrawn = "";
let mapSt = null, lastMapPoll = 0, mapBusy = false, thumbsShown = null, reportShown = null;

async function post(path, body, timeout) {
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), timeout || CFG.timeout_ms);
  const t = performance.now();
  try {
    const r = await fetch(path, {method: body === undefined ? "GET" : "POST", headers: {"Content-Type": "application/json"},
                                 body: body === undefined ? undefined : JSON.stringify(body), signal: ctl.signal,
                                 cache: "no-store"});
    const j = await r.json();
    lastOk = performance.now(); rtt = Math.round(lastOk - t);
    return j;
  } catch (e) {
    return {ok: false, error: "no_answer", detail: "no answer from the Pi (Wi-Fi?)"};
  } finally { clearTimeout(timer); }
}

function take(j) {
  if (j.ok) {
    st = j.result; err = "";
    if (st.mapping) mapSt = st.mapping;
    if ("active" in st) { active = st.active; mine = !!st.mine; }
    if (st.ended && st.ended.why) { /* shown in the note */ }
  } else if (j.error === "not_active") { active = false; mine = false; err = j.detail; }
  else if (j.error === "teleop_active") { mine = false; err = j.detail; }
  else err = (j.error === "robotd_down" ? "robotd is not running: pi/tools/demo_up.sh" : j.detail || j.error);
  render();
}

function stickBody(extra) { seq += 1; return Object.assign({owner, seq, x: +stick.x.toFixed(3), y: +stick.y.toFixed(3), speed, rtt_ms: rtt}, extra || {}); }

async function sendStick() {
  inflight = true;
  take(await post("/stick", stickBody()));
  inflight = false;
}

function release(why) {
  stick = {x: 0, y: 0}; held = false; drawKnob();
  if (active && mine) {
    if (why === "page_hidden" && navigator.sendBeacon) {
      navigator.sendBeacon("/release", JSON.stringify(stickBody({why})));
    } else post("/stick", stickBody()).then(take);     // at once, even with another update in flight
  }
}

function tick() {
  const now = performance.now();
  if (active && mine && !document.hidden) { if (!inflight) sendStick(); }
  else if (now - lastPoll > CFG.poll_ms && !inflight) {
    lastPoll = now; inflight = true;
    post("/state?owner=" + owner).then(j => { inflight = false; take(j); });
  }
  renderLink();
  if (now - lastMapPoll > CFG.map_poll_ms && !mapBusy) {
    lastMapPoll = now;
    post("/map/state").then(j => { if (j.ok) { mapSt = j.result; renderMap(); } });
  }
}

function renderLink() {
  const fresh = performance.now() - lastOk < CFG.link_ok_ms;
  let why = "";
  if (!fresh) why = "NO LINK";
  else if (st && !st.serial_ok) why = "NO ESP32";
  else if (st && st.latched) why = "LATCHED";
  else if (st && st.esp32_mode && st.esp32_mode !== "REMOTE") why = st.esp32_mode;
  else if (st && (!st.tof || st.tof.age_ms > 500)) why = "NO TOF";
  $("link").textContent = why || ("LINK OK " + (rtt === null ? "" : rtt + " ms"));
  $("link").className = "pill " + (why ? "bad" : "ok");
}

function zone(id, v, t0) {
  const el = $(id);
  el.querySelector("b").textContent = v === null || v === undefined ? "-" : v >= 4000 ? "far" : v;
  el.className = "z" + (v !== null && t0 && v < t0 ? " t0" : v !== null && t0 && v < t0 + 150 ? " near" : "");
}

function note(text, kind) { $("note").textContent = text; $("note").className = kind || ""; }

function render() {
  if (!st) { if (err) note(err, "bad"); return; }
  const t0 = st.t0_mm, tof = st.tof || {};
  zone("zl", tof.l ?? null, t0); zone("zc", tof.c ?? null, t0); zone("zr", tof.r ?? null, t0);
  if (speed === null) speed = st.speed || CFG.speed_default;
  if (st.speed && active && mine) speed = speed || st.speed;
  renderSpeed();
  drawSectors();
  $("pad").className = active && mine ? "" : "off";
  $("start").disabled = active && mine;
  $("start").textContent = active && !mine ? "Take over" : "Start driving";
  $("end").disabled = !(active && mine);
  const m = active ? (st.mode || "-") + (st.armed === false ? " (centre)" : "") + " " + (st.vcap || "") : "not driving";
  $("mode").textContent = m;
  const t = st.tier0 && st.tier0.last;
  if (t && t.ago_ms < 400 && lastTier0Seen !== st.tier0.n) { lastTier0Seen = st.tier0.n; try { navigator.vibrate && navigator.vibrate(250); } catch (e) {} }
  const pano = st.pano, pl = st.pano_last;
  if (err) note(err, "bad");
  else if (pano) note("Panorama " + pano.id + ": " + pano.k + "/" + pano.n + (pano.frame === "relative" ?
                      " (heading not anchored: relative to the start)" : "") + ". Touch the stick or STOP to cancel.", "warn");
  else if (pl && pl.t && st.server_t - pl.t < 6000 && !pl.kept) note("Panorama cancelled (" + pl.result + ", " + pl.frames +
                      " of 6 frames): nothing kept.", "warn");
  else if (pl && pl.t && st.server_t - pl.t < 4000 && pl.kept) note("Panorama " + pl.id + " kept: 6 frames, worst heading error " +
                      pl.max_err_deg + " deg.", "");
  else if (t && t.ago_ms < 6000) note("TIER 0 stop" + (t.min ? " at " + t.min + " mm" : "") + (t.why === "stale" ? " (ToF stalled)" : "") +
                                      ". Centre the stick, then pivot away or pull back.", "bad");
  else if (!active) note(st.ended ? "Not driving: ended (" + st.ended.why + (st.ended.stopped_by ? ", " + st.ended.stopped_by : "") +
                                    "). Start to drive again." : st.behavior ? st.behavior + " is running: STOP it first."
                                    : "Not driving. Tap Start driving.", st.ended && st.ended.why !== "end" ? "warn" : "");
  else if (!mine) note("Another page is driving. Take over to drive from here.", "warn");
  else if (st.armed === false) note("Centre the stick to drive" + (st.last_stop ? " (stopped: " + st.last_stop.why + ")" : "") + ".", "warn");
  else if (st.mode === "back_hold") note("Backed up " + st.back_mm + " mm. Let go and pull again for another.", "");
  else note(st.last_stop && st.last_stop.ago_ms < 3000 ? "Stopped: " + st.last_stop.why + "." : "Driving: " + (st.mode || ""), "");
  if (pl && pl.kept && thumbsShown !== pl.id) showThumbs(pl);
  renderMap();
}

function fileUrl(sess, path) { return "/mapfile/" + encodeURIComponent(sess) + "/" + path + "?t=" + Date.now(); }

function showThumbs(pl) {
  const box = $("thumbs"), sess = mapSt && (mapSt.id || (mapSt.last && mapSt.last.id));
  if (!sess) return;
  thumbsShown = pl.id; box.innerHTML = "";
  for (const t of pl.thumbs) { const i = document.createElement("img"); i.src = fileUrl(sess, t); i.alt = "panorama frame"; box.appendChild(i); }
  box.hidden = false;
}

const KIND_NAME = {map: "mapping", anchors: "anchor pass", check: "check drive"};
function renderMap() {
  const m = mapSt, on = !!(m && m.active);
  $("mapBtn").textContent = mapBusy ? "Working..." : on ? "Finish " + (KIND_NAME[m.kind] || "mapping") : "Start " +
    (KIND_NAME[$("mapKind").value] || "mapping");
  $("panoBtn").hidden = !on; $("mapKind").hidden = on;
  $("mapBtn").className = on ? "on" : "";
  $("mapBtn").disabled = mapBusy;
  $("panoBtn").disabled = !(on && active && mine && st && !st.pano);
  if (on) $("mapinfo").textContent = (m.kind && m.kind !== "map" ? KIND_NAME[m.kind][0].toUpperCase() + KIND_NAME[m.kind].slice(1) : "Mapping") + " " + m.id + ": " + Math.floor(m.elapsed_s / 60) + " min, " + (m.trail_mm / 1000).toFixed(1) +
    " m, " + m.places + " places" + (m.cancelled ? " (" + m.cancelled + " cancelled)" : "") + ", heading " + m.heading +
    (m.wifi_dbm !== null && m.wifi_dbm !== undefined ? ", Wi-Fi " + m.wifi_dbm + " dBm" : "");
  else $("mapinfo").textContent = m && m.last ? "Last map: " + m.last.id : "Not mapping.";
  const last = m && !on ? m.last : null;
  if (last && reportShown !== last.id) {
    reportShown = last.id;
    const lc = last.loop_closure || {}, lines = [last.id + " (" + (KIND_NAME[last.kind] || "mapping") + "): " + last.places +
      " places, " + (last.trail_mm / 1000).toFixed(1) + " m, longest trail gap " + last.max_gap_ms + " ms"];
    if (last.graph_written === false && last.graph_why) lines.push("House graph kept: " + last.graph_why);
    if (last.correction) { const c = last.correction; lines.push(c.error ? "Correction: " + c.error : "Correction of " + c.base + " with " +
      c.anchor_sessions.length + " anchor pass(es): loop closure " + c.loop_before_mm + " mm before, " + c.loop_held_out_mm + " mm after"); }
    if (last.separation && last.separation.n) lines.push("Repeat passes: median " + last.separation.median_mm + " mm, p90 " + last.separation.p90_mm + " mm");
    for (const [id, a] of Object.entries(last.anchors || {})) {
      if (a.role === "home_check") { lines.push("tag " + id + " (home, check): " + (a.n ? a.x_mm + ", " + a.y_mm + " mm, " + a.heading_deg + " deg" : "not seen")); continue; }
      const unc = a.sd_mm !== undefined ? " +/- " + a.sd_mm + " mm / " + a.sd_heading_deg + " deg" : ", spread " + a.spread_mm + " mm / " + a.heading_spread_deg + " deg";
      lines.push("tag " + id + ": " + (a.n ? a.x_mm + ", " + a.y_mm + " mm facing " + a.heading_deg + " deg" + unc + ", " + a.n + " sightings" : "no usable sightings") +
        ((last.written || []).includes(+id) ? ": WRITTEN" : ": not written (" + a.why + ")"));
    }
    if (last.kind !== "anchors") lines.push(lc.reported ? "Loop closure: " + lc.dist_mm + " mm (" + lc.dx_mm + ", " + lc.dy_mm + "), " + lc.dh_deg + " deg after " +
      (lc.loop_mm / 1000).toFixed(1) + " m" : "Loop closure: not reported (" + lc.why + ")");
    $("report").textContent = lines.join("\n");
    if (last.image) { const i = document.createElement("img"); i.src = fileUrl(last.id, last.image); i.alt = "map"; $("report").appendChild(i); }
    $("report").hidden = false;
  }
}

$("mapKind").addEventListener("change", renderMap);
$("mapBtn").addEventListener("click", async () => {
  const m = mapSt, on = !!(m && m.active), kind = on ? (m.kind || "map") : $("mapKind").value;
  let body = on ? {} : {kind};
  if (on) {
    const what = {map: "The recorder stops and the map is built.", anchors: "The recorder stops and the anchors are corrected " +
      "with this pass (the house graph's places are kept).", check: "The recorder stops and the drive is reported (nothing is written)."};
    if (!confirm("Finish " + KIND_NAME[kind] + "? " + what[kind])) return;
    const g = m.graph;
    if (kind === "map" && g && g.places && g.session !== m.id)
      body.replace_places = confirm("Replace the house graph's " + g.places + " places (session " + g.session + ") with this session's " +
        m.places + "?\n\nOK: replace them.\nCancel: keep the house graph as it is (this session stays on disk).");
  }
  mapBusy = true; renderMap();
  if (!on) { $("report").hidden = true; $("thumbs").hidden = true; reportShown = null; }
  const j = await post(on ? "/map/finish" : "/map/start", body, on ? 35000 : 4000);
  mapBusy = false;
  if (j.ok) mapSt = on ? {active: false, last: j.result} : j.result;
  else note((on ? "Finish" : "Start") + " mapping: " + (j.detail || j.error), "bad");
  lastMapPoll = performance.now(); renderMap();
});
$("panoBtn").addEventListener("click", async () => {
  stick = {x: 0, y: 0}; held = false; drawKnob();
  $("thumbs").hidden = true;
  const j = await post("/pano", {owner}, 4000);
  if (j.ok) take(j); else note("Panorama: " + (j.detail || j.error), "bad");
});

function renderSpeed() {
  const box = $("speed");
  if (!box.children.length) {
    for (const k of ["creep", "slow", "med"]) {
      const b = document.createElement("button"); b.dataset.k = k;
      b.addEventListener("click", () => { speed = k; renderSpeed(); if (active && mine && !inflight) sendStick(); });
      box.appendChild(b);
    }
  }
  for (const b of box.children) {
    const k = b.dataset.k, v = st && st.speeds ? st.speeds[k] : null;
    b.innerHTML = k + "<small>" + (v ? v + (st.speeds[k] < CFG.presets[k] ? " cap" : "") : "") + "</small>";
    b.className = k === speed ? "sel" : "";
  }
}

function drawSectors() {
  const s = CFG.sectors, key = JSON.stringify(s);
  if (sectorsDrawn === key) return;
  sectorsDrawn = key;
  const R = 100, wedge = (a0, a1, r0, fill) => {        // angles from straight up, clockwise, degrees
    const p = (a, r) => [r * Math.sin(a * Math.PI / 180), -r * Math.cos(a * Math.PI / 180)];
    const [x0, y0] = p(a0, R), [x1, y1] = p(a1, R), [x2, y2] = p(a1, r0), [x3, y3] = p(a0, r0);
    return `<path d="M${x3} ${y3} L${x0} ${y0} A${R} ${R} 0 0 1 ${x1} ${y1} L${x2} ${y2} A${r0} ${r0} 0 0 0 ${x3} ${y3}Z" fill="${fill}"/>`;
  };
  const dz = s.dead_zone * R, dc = s.drive_cone_deg, bc = s.back_cone_deg;
  $("sect").innerHTML = wedge(-dc, dc, dz, "#2f8f5755") + wedge(180 - bc, 180 + bc, s.back_push * R, "#2a5d8f66") +
    `<circle r="${dz}" fill="#39424c"/>` +
    `<text x="0" y="-70" fill="#cfd6dc" font-size="13" text-anchor="middle">drive</text>` +
    `<text x="-72" y="5" fill="#cfd6dc" font-size="13" text-anchor="middle">pivot</text>` +
    `<text x="72" y="5" fill="#cfd6dc" font-size="13" text-anchor="middle">pivot</text>` +
    `<text x="0" y="86" fill="#cfd6dc" font-size="13" text-anchor="middle">back</text>`;
  $("help").textContent = "Up: straight ahead (heading held; a little sideways trims it). Sideways: turn on the spot. " +
    "Pull down past the ring: one back-up of " + s.back_mm + " mm (let go and pull again for more). Let go: stop. " +
    "No stick update for " + s.deadman_ms + " ms: the car stops by itself.";
}

function drawKnob() {
  const k = $("knob");
  k.style.left = (35 + stick.x * 35) + "%"; k.style.top = (35 - stick.y * 35) + "%";
}

const pad = $("pad");
function fromEvent(e) {
  const r = pad.getBoundingClientRect(), cx = r.left + r.width / 2, cy = r.top + r.height / 2, R = r.width / 2;
  let x = (e.clientX - cx) / R, y = -(e.clientY - cy) / R;
  const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; }
  stick = {x, y}; drawKnob();
}
pad.addEventListener("pointerdown", e => { if (!(active && mine)) return; held = true; pad.setPointerCapture(e.pointerId); fromEvent(e); e.preventDefault(); });
pad.addEventListener("pointermove", e => { if (held) fromEvent(e); });
for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) pad.addEventListener(ev, () => { if (held) release("release"); });

let stopAt = -1e9;
async function doStop() {                 // on the touch itself (pointerdown), not the click: no tap delay, and a
  if (performance.now() - stopAt < 400) return;   // second finger or a double-tap guard can never swallow it
  stopAt = performance.now();
  stick = {x: 0, y: 0}; held = false; drawKnob();
  const j = await post("/stop", {}, 2000);
  note(j.ok ? "STOP sent." : "STOP: " + (j.detail || j.error), j.ok ? "warn" : "bad");
  lastPoll = 0;
}
$("stop").addEventListener("pointerdown", e => { e.preventDefault(); doStop(); });
$("stop").addEventListener("click", doStop);
$("start").addEventListener("click", async () => {
  const j = await post("/start", {owner, speed, takeover: active && !mine}, 4000);
  take(j);
  if (j.ok) { seq = Math.max(seq, (j.result.seq || 0)); try { wake = await navigator.wakeLock.request("screen"); } catch (e) {} }
});
$("end").addEventListener("click", async () => {
  stick = {x: 0, y: 0}; drawKnob();
  take(await post("/end", {owner}, 4000));
  lastPoll = 0;
  try { wake && wake.release(); } catch (e) {}
});
function camShow() {
  $("camBtn").className = camOn ? "on" : ""; $("camBox").className = camOn ? "on" : "";
  $("cam").hidden = !camOn; $("camLag").hidden = !camOn;
}
$("camBtn").addEventListener("click", () => { camOn = !camOn; camShow(); if (camOn) camNext(); });

// The camera view: on from the start, its own requests (the stick never waits for it), at most camera_fps. The
// delay shown is the frame's age when the server sent it (robotd's capture time to the reply) plus half the round
// trip less the server's time (the way down) plus the download, decode and paint.
const nextPaint = () => new Promise(res => requestAnimationFrame(() => requestAnimationFrame(res)));
async function camNext() {
  if (!camOn || camBusy || document.hidden) return;
  camBusy = true;
  const t0 = performance.now(), ctl = new AbortController(), timer = setTimeout(() => ctl.abort(), 3000);
  let ok = false;
  try {
    const r = await fetch("/frame.jpg?t=" + Date.now(), {cache: "no-store", signal: ctl.signal});
    const t1 = performance.now();
    if (r.ok) {
      const age = +r.headers.get("X-Frame-Age-Ms"), srv = +r.headers.get("X-Server-Ms");
      const url = URL.createObjectURL(await r.blob()), img = $("cam");
      await new Promise((res, rej) => { img.onload = res; img.onerror = rej; img.src = url; });
      if (camUrl) URL.revokeObjectURL(camUrl);
      camUrl = url;
      await nextPaint();
      const lag = age + Math.max(0, (t1 - t0 - srv) / 2) + (performance.now() - t1);
      camLags.push(Math.round(lag)); if (camLags.length > 30) camLags.shift();
      const s = [...camLags].sort((a, b) => a - b), med = s[s.length >> 1];
      window.camStats.frames += 1; window.camStats.lag_ms = med;
      // robotd's camera watch: no new frame for a while (the 2026-11-13 freeze). Driving never depends on the view
      const stalled = r.headers.get("X-Camera-Stalled") === "1", reopens = +r.headers.get("X-Camera-Reopens");
      window.camStats.stalled = stalled; window.camStats.reopens = reopens;
      $("camLag").textContent = stalled ? "camera stalled " + (age / 1000).toFixed(0) + " s, reopening (" + reopens + ")"
        : med + " ms";
      $("camLag").classList.toggle("stall", stalled);
      ok = true;
    } else $("camLag").textContent = "no camera";
  } catch (e) { $("camLag").textContent = "no frame"; }
  clearTimeout(timer);
  camBusy = false;
  setTimeout(camNext, ok ? Math.max(0, 1000 / CFG.camera_fps - (performance.now() - t0)) : 1000);
}

// No zoom. iOS Safari ignores user-scalable=no: stop its gesture events (pinch), a two-finger move, a second tap
// within 300 ms (double-tap zoom; a button's click that this swallows is replayed, STOP acts on the touch itself),
// double-click and the long-press menu. If the page still ends up zoomed, Reset view appears.
const zg = window.zoomGuard;
for (const ev of ["gesturestart", "gesturechange", "gestureend"])
  document.addEventListener(ev, e => { e.preventDefault(); zg.gestures += 1; }, {passive: false});
document.addEventListener("touchmove", e => {
  if (e.touches.length > 1 || (e.scale !== undefined && e.scale !== 1)) { e.preventDefault(); zg.pinch_moves += 1; }
}, {passive: false});
let lastTouchEnd = -1e9;
document.addEventListener("touchend", e => {
  const now = performance.now();
  if (now - lastTouchEnd < 300 && e.cancelable) {
    e.preventDefault(); zg.double_taps += 1;
    const b = e.target.closest && e.target.closest("button");
    if (b && !b.disabled && b.id !== "stop") { zg.replayed += 1; b.click(); }
  }
  lastTouchEnd = now;
}, {passive: false});
document.addEventListener("dblclick", e => { e.preventDefault(); zg.dblclicks += 1; }, {passive: false});
document.addEventListener("contextmenu", e => { e.preventDefault(); zg.menus += 1; });
const vv = window.visualViewport;
function placeReset() {
  const b = $("resetView"), zoomed = !!vv && vv.scale > 1.02;
  b.hidden = !zoomed;
  if (zoomed) b.style.transform = `translate(${vv.offsetLeft + 10}px, ${vv.offsetTop + 10}px) scale(${1 / vv.scale})`;
}
function resetView() {
  const m = document.querySelector("meta[name=viewport]");
  m.setAttribute("content", CFG.viewport + ", minimum-scale=1.0");  // a changed viewport tag is applied again: scale 1
  setTimeout(() => { m.setAttribute("content", CFG.viewport); window.scrollTo(0, 0); placeReset(); }, 60);
}
if (vv) { vv.addEventListener("resize", placeReset); vv.addEventListener("scroll", placeReset); }
$("resetView").addEventListener("click", resetView);

document.addEventListener("visibilitychange", () => {
  if (document.hidden) release("page_hidden");
  else { lastPoll = 0; camNext(); }
});
window.addEventListener("pagehide", () => release("page_hidden"));
window.addEventListener("blur", () => { if (held) release("release"); });
setInterval(tick, 1000 / CFG.stick_hz);
camShow(); camNext(); placeReset();
render();
</script></body></html>
"""


class RobotdLink:
    """Three connections to robotd, so a camera frame never delays a stick update and STOP never waits behind
    either."""

    def __init__(self, state_dir):
        path = Path(state_dir) / SOCKET_NAME
        self.ctl = Client(path, timeout_s=ROBOTD_TIMEOUT_S)
        self.stop = Client(path, timeout_s=ROBOTD_TIMEOUT_S)
        self.frame = Client(path, timeout_s=ROBOTD_TIMEOUT_S)
        self.map = Client(path, timeout_s=FINISH_TIMEOUT_S)       # Finish takes seconds: never in the stick's way

    def close(self):
        for c in (self.ctl, self.stop, self.frame, self.map):
            c.close()


def page_config():
    """What the page needs to know before robotd answers: rates, and the stick's sectors as teleop.yaml sets them."""
    from robot import teleop
    try:
        cfg = teleop.load()
    except ValueError:
        cfg = dict(teleop.DEFAULTS)
    return {"stick_hz": STICK_HZ, "link_ok_ms": LINK_OK_MS, "timeout_ms": REQUEST_TIMEOUT_MS, "poll_ms": STATE_POLL_MS,
            "camera_fps": CAMERA_FPS, "viewport": VIEWPORT, "presets": teleop.SPEEDS, "map_poll_ms": MAP_POLL_MS, "speed_default": cfg["speed_default"],
            "sectors": {k: cfg[k] for k in ("dead_zone", "drive_cone_deg", "back_cone_deg", "back_push", "back_mm",
                                            "deadman_ms")}}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"           # keep-alive: one connection carries the stick stream
    link = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype, headers=None):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        for k, v in (headers or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):  # the page went away mid-request (navigated, locked)
            self.close_connection = True

    def _json(self, reply):
        self._send(200, json.dumps(reply).encode(), "application/json")

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n > 4096:
            raise ValueError("request too long")
        raw = self.rfile.read(n) if n else b""
        d = json.loads(raw or b"{}")
        if not isinstance(d, dict):
            raise ValueError("need a JSON object")
        return d

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            return self._send(200, PAGE.replace("__VIEWPORT__", VIEWPORT).replace("__CFG__", json.dumps(page_config())).encode(),
                              "text/html; charset=utf-8")
        if u.path == "/state":
            owner = (parse_qs(u.query).get("owner") or [None])[0]
            return self._json(self.link.ctl.call("teleop_state", **({"owner": owner} if owner else {})))
        if u.path == "/map/state":
            return self._json(self.link.map.call("mapping_state"))
        if u.path.startswith("/mapfile/"):
            return self._mapfile(u.path[len("/mapfile/"):])
        if u.path == "/frame.jpg":
            t0 = time.monotonic()
            r = self.link.frame.call("camera_frame", width=CAMERA_WIDTH, quality=CAMERA_QUALITY)
            t1 = time.monotonic()
            if not r.get("ok"):
                return self._send(503, (r.get("detail") or r.get("error", "")).encode(), "text/plain")
            jpg = base64.b64decode(r["result"]["jpeg_b64"])
            age = r["result"].get("age_ms", 0) + (time.monotonic() - t1) * 1000   # the frame's age as it leaves
            return self._send(200, jpg, "image/jpeg", {"X-Frame-Age-Ms": str(round(age)),
                                                       "X-Server-Ms": str(round((time.monotonic() - t0) * 1000)),
                                                       "X-Camera-Stalled": "1" if r["result"].get("stalled") else "0",
                                                       "X-Camera-Reopens": str(r["result"].get("reopens", 0))})
        self._send(404, b"not found", "text/plain")

    def _mapfile(self, rest):
        """A picture from a mapping session robotd names (the active one or the last finished): only .jpg and .png
        inside that folder."""
        from urllib.parse import unquote
        sess, _, rel = rest.partition("/")
        sess = unquote(sess)
        r = self.link.map.call("mapping_state")
        st = r.get("result") or {}
        dirs = [st.get("dir")] + [(st.get("last") or {}).get("dir")]
        base = next((Path(d) for d in dirs if d and Path(d).name == sess), None)
        if base is None or Path(rel).suffix.lower() not in (".jpg", ".png"):
            return self._send(404, b"not found", "text/plain")
        f = (base / unquote(rel)).resolve()
        if base.resolve() not in f.parents or not f.is_file():
            return self._send(404, b"not found", "text/plain")
        return self._send(200, f.read_bytes(), "image/png" if f.suffix.lower() == ".png" else "image/jpeg")

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            b = self._body()
        except ValueError as e:
            return self._json({"ok": False, "error": "bad_args", "detail": str(e)})
        if path == "/stop":
            return self._json(self.link.stop.call("stop", why="joystick"))
        if path == "/map/start":
            return self._json(self.link.map.call("mapping_start", kind=b.get("kind") or "map"))
        if path == "/map/finish":
            rp = b.get("replace_places")
            return self._json(self.link.map.call("mapping_finish", **({"replace_places": bool(rp)} if rp is not None else {})))
        owner = b.get("owner")
        if path == "/start":
            args = {"owner": owner, "takeover": bool(b.get("takeover"))}
            if b.get("speed"):
                args["speed"] = b["speed"]
            return self._json(self.link.ctl.call("teleop_start", **args))
        if path == "/pano":
            return self._json(self.link.ctl.call("teleop_panorama", owner=owner))
        if path in ("/stick", "/release"):
            args = {k: b[k] for k in ("x", "y", "seq", "rtt_ms") if k in b and b[k] is not None}
            if path == "/release":                  # the page went away (sendBeacon): a centred stick
                args.update(x=0, y=0, why="page_hidden")
            elif b.get("speed"):
                args["speed"] = b["speed"]
            return self._json(self.link.ctl.call("teleop_stick", owner=owner, **args))
        if path == "/end":
            return self._json(self.link.ctl.call("teleop_end", **({"owner": owner} if owner else {})))
        self._send(404, b"not found", "text/plain")


def make_server(state_dir, port=HTTP_PORT, host="0.0.0.0"):
    link = RobotdLink(state_dir)
    srv = ThreadingHTTPServer((host, port), type("JoystickHandler", (Handler,), {"link": link}))
    srv.daemon_threads = True
    srv.link = link
    return srv


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serve", action="store_true", help="start the phone page")
    ap.add_argument("--http-port", type=int, default=HTTP_PORT)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--state-dir", default=str(STATE_DIR), help="robotd's state folder (its control socket)")
    args = ap.parse_args(argv)
    if not args.serve:
        ap.error("give --serve")
    try:
        srv = make_server(args.state_dir, args.http_port, args.host)
    except OSError as e:
        print(f"port {args.http_port} is not free ({e.strerror}): stop what uses it, or use --http-port", file=sys.stderr)
        return 1
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    r = srv.link.ctl.call("ping")
    print("robotd: " + (f"run {r['result']['run_id']}" if r.get("ok") else
                        f"not answering on {Path(args.state_dir) / SOCKET_NAME} (start it: pi/tools/demo_up.sh)"))
    print("Open on the phone (same Wi-Fi):")
    print(f"  http://{socket.gethostname()}.local:{args.http_port}")
    ip = lan_ip()
    if ip:
        print(f"  http://{ip}:{args.http_port}")
    print("Ctrl+C here to stop (it ends any joystick session: the car stops).", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        r = srv.link.ctl.call("teleop_end", why="joystick_exit")
        if r.get("ok"):
            print("joystick session ended, car stopped")
        srv.server_close()
        srv.link.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
