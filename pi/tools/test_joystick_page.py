#!/usr/bin/env python3
"""The joystick page itself in headless Chromium, against robotd on the fake ESP32 (semantic stage 3). No hardware.

Drives the real page through the Chrome DevTools protocol over --remote-debugging-pipe (no extra packages): loads it
idle, Start (the page's centred stream arms the session), a drag up drives forward, letting go stops it (why release),
a drag right pivots right, the camera view is on from the start and shows frames with their delay, the speed selector
reaches robotd, STOP ends the session and the page says so, Start again works, leaving the page stops the stream. Then
the phone part (2026-11-13): the driving screen fits an iPhone SE, 14 and 15 Pro Max in portrait, touch-action on the controls, double-tap and pinch (touch events and Chromium's pinch gesture) do
not zoom, a double-tapped button still gets its click, no long-press menu, Reset view appears when zoomed (by the
emulator), touch driving with the camera off, STOP on the touch itself. A phone is still the real test: Chromium is not
Safari (gesture events, its own zoom rules).

Run: python3 pi/tools/test_joystick_page.py   (about 20 s; needs /usr/bin/chromium)
"""

import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "sim"))
import joystick  # noqa: E402
from test_go_to_tag import Rig  # noqa: E402

failures = []


def check(label, ok, detail=""):
    print(f"[{'ok' if ok else 'WRONG'}] {label}" + (f": {detail}" if detail else ""), flush=True)
    if not ok:
        failures.append(label)


class Chrome:
    """Headless Chromium with the DevTools protocol on fds 3 (to it) and 4 (from it), messages ending in a NUL."""

    def __init__(self, profile):
        r3, w3 = os.pipe()
        r4, w4 = os.pipe()

        def fds():
            os.dup2(r3, 3)
            os.dup2(w4, 4)
        self.p = subprocess.Popen([shutil.which("chromium"), "--headless=new", "--no-sandbox", "--disable-gpu",
                                   f"--user-data-dir={profile}", "--remote-debugging-pipe"], preexec_fn=fds,
                                  close_fds=False, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL)
        os.close(r3)
        os.close(w4)
        self.w, self.r = os.fdopen(w3, "wb", buffering=0), os.fdopen(r4, "rb", buffering=0)
        self.n, self.buf, self.sid = 0, b"", None

    def send(self, method, params=None, session=True):
        self.n += 1
        msg = {"id": self.n, "method": method, "params": params or {}}
        if session and self.sid:
            msg["sessionId"] = self.sid
        self.w.write(json.dumps(msg).encode() + b"\0")
        while True:
            while b"\0" not in self.buf:
                chunk = self.r.read(65536)
                if not chunk:
                    raise RuntimeError("chromium closed the pipe")
                self.buf += chunk
            line, self.buf = self.buf.split(b"\0", 1)
            m = json.loads(line)
            if m.get("id") == self.n:
                if "error" in m:
                    raise RuntimeError(m["error"])
                return m.get("result")

    def open(self, url):
        tid = self.send("Target.createTarget", {"url": "about:blank"})["targetId"]
        self.sid = self.send("Target.attachToTarget", {"targetId": tid, "flatten": True})["sessionId"]
        self.send("Emulation.setDeviceMetricsOverride", {"width": 390, "height": 844, "deviceScaleFactor": 1,
                                                         "mobile": True})
        self.send("Page.navigate", {"url": url})

    def js(self, expr):
        return self.send("Runtime.evaluate", {"expression": expr, "returnByValue": True})["result"].get("value")

    def metrics(self, w, h):
        self.send("Emulation.setDeviceMetricsOverride", {"width": w, "height": h, "deviceScaleFactor": 3, "mobile": True})

    def touch(self, kind, pts):
        self.send("Input.dispatchTouchEvent", {"type": kind, "touchPoints": [{"x": x, "y": y} for x, y in pts]})

    def tap(self, x, y):
        self.touch("touchStart", [(x, y)])
        self.touch("touchEnd", [])

    def centre(self, sel):
        r = json.loads(self.js(f"JSON.stringify(document.querySelector('{sel}').getBoundingClientRect())"))
        return r["x"] + r["width"] / 2, r["y"] + r["height"] / 2

    def mouse(self, kind, x, y):
        self.send("Input.dispatchMouseEvent", {"type": kind, "x": x, "y": y, "button": "left", "buttons": 1,
                                               "clickCount": 1})

    def close(self):
        try:
            self.send("Browser.close", session=False)
        except (RuntimeError, OSError):
            pass
        try:
            self.p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.p.kill()


# Phones (CSS px of the viewport with Safari's bars showing, portrait): iPhone SE, 13/14, 15 Pro Max
PHONES = {"iPhone SE": (375, 548), "iPhone 14": (390, 664), "iPhone 15 Pro Max": (430, 740)}
DRIVING = ("#link", "#cam", "#tof", "#note", "#speed", "#mapBtn", "#mapKind", "#pad", "#stop", "#start", "#end")


def touch_checks(ch, rig):
    """Phone touches (2026-11-13): the page must never zoom, fit one screen, keep the camera optional."""
    ch.send("Emulation.setTouchEmulationEnabled", {"enabled": True, "maxTouchPoints": 5})
    for name, (w, h) in PHONES.items():
        ch.metrics(w, h)
        time.sleep(0.3)
        lay = json.loads(ch.js("JSON.stringify({ih: innerHeight, iw: innerWidth, sw: document.documentElement.scrollWidth, "
                               "r: Object.fromEntries(%s.map(s => [s, document.querySelector(s).getBoundingClientRect()]))})"
                               % json.dumps(list(DRIVING))))
        out = [s for s, r in lay["r"].items() if r["bottom"] > lay["ih"] + 0.5 or r["height"] < 1]
        pad = lay["r"]["#pad"]
        check(f"{name} {w}x{h}: stick, STOP, speed, mapping row, camera on one screen, no sideways scroll",
              not out and lay["sw"] <= lay["iw"] and pad["width"] >= 140 and abs(pad["width"] - pad["height"]) < 1,
              f"off screen {out}; stick {pad['width']:.0f} px; STOP {lay['r']['#stop']['height']:.0f} px tall")
    ch.metrics(390, 664)
    time.sleep(0.3)
    ta = json.loads(ch.js("JSON.stringify(Object.fromEntries(['html', '#pad', '#stop', '#speed button', '#mapBtn', '#start', "
                          "'#camBtn'].map(s => [s, getComputedStyle(document.querySelector(s)).touchAction])))"))
    check("touch-action: none on the stick and every button, manipulation on the page", ta.pop("html") == "manipulation"
          and set(ta.values()) == {"none"}, str(ta))
    us = ch.js("getComputedStyle(document.body).userSelect")
    check("no text selection", us == "none", us)
    zg = lambda: json.loads(ch.js("JSON.stringify(window.zoomGuard)"))   # noqa: E731
    scale = lambda: ch.js("visualViewport.scale")                          # noqa: E731
    # double-tap on the note (not a control), then on a speed button: no zoom; the button's second tap still counts
    x, y = ch.centre("#note")
    ch.tap(x, y)
    time.sleep(0.08)
    ch.tap(x, y)
    time.sleep(0.4)
    check("double-tap on the page: stopped, no zoom", zg()["double_taps"] >= 1 and scale() == 1, f"{zg()}, scale {scale()}")
    ch.js("document.querySelector('#speed button[data-k=slow]').click()")
    r0 = zg()["replayed"]
    x, y = ch.centre("#speed button[data-k=creep]")
    ch.tap(x, y)
    time.sleep(0.08)
    ch.tap(x, y)
    time.sleep(0.4)
    sel = ch.js("document.querySelector('#speed button.sel').dataset.k")
    check("double-tap on a button: no zoom, its click still lands", sel == "creep" and zg()["replayed"] == r0 + 1
          and scale() == 1, f"selected {sel}, {zg()}")
    # pinch: two fingers apart (the touch events), then Chromium's own pinch gesture
    ch.touch("touchStart", [(150, 300), (240, 300)])
    for k in range(1, 6):
        ch.touch("touchMove", [(150 - 15 * k, 300 - 10 * k), (240 + 15 * k, 300 + 10 * k)])
    ch.touch("touchEnd", [])
    ch.send("Input.synthesizePinchGesture", {"x": 195, "y": 300, "scaleFactor": 2.5, "relativeSpeed": 800,
                                             "gestureSourceType": "touch"})
    time.sleep(0.5)
    check("pinch: two-finger moves stopped, no zoom", zg()["pinch_moves"] >= 5 and scale() == 1, f"{zg()}, scale {scale()}")
    ch.js("document.body.dispatchEvent(new MouseEvent('contextmenu', {bubbles: true, cancelable: true}))")
    check("no long-press menu", zg()["menus"] >= 1)
    # Reset view: hidden at scale 1; shown, inside the visible area, when zoomed. Chromium keeps to the viewport tag, so
    # the tag is first loosened as iOS Safari treats it (user-scalable=no ignored), then the emulator zooms to 2x
    check("Reset view hidden at scale 1", ch.js("document.getElementById('resetView').hidden"))
    ch.js("document.querySelector('meta[name=viewport]').setAttribute('content', 'width=device-width, initial-scale=1')")
    time.sleep(0.2)
    ch.send("Emulation.setPageScaleFactor", {"pageScaleFactor": 2})
    time.sleep(0.4)
    rv = json.loads(ch.js("JSON.stringify({s: visualViewport.scale, hidden: document.getElementById('resetView').hidden, "
                          "r: document.getElementById('resetView').getBoundingClientRect(), "
                          "ox: visualViewport.offsetLeft, oy: visualViewport.offsetTop, vw: visualViewport.width})"))
    inside = rv["ox"] <= rv["r"]["x"] <= rv["ox"] + rv["vw"] and rv["oy"] <= rv["r"]["y"] <= rv["oy"] + 60
    check("zoomed: Reset view shows in the visible corner", rv["s"] > 1.5 and not rv["hidden"] and inside, json.dumps(rv)[:160])
    ch.send("Emulation.setPageScaleFactor", {"pageScaleFactor": 1})   # the emulator's own zoom off; the page stays
    ch.js("document.getElementById('resetView').click()")                  # zoomed only if Reset view fails
    time.sleep(0.5)
    rv = json.loads(ch.js("JSON.stringify({s: visualViewport.scale, hidden: document.getElementById('resetView').hidden, "
                          "tag: document.querySelector('meta[name=viewport]').content})"))
    check("Reset view: the page's viewport tag back, the button hidden (that Safari then returns to scale 1: phone only)", rv["s"] == 1 and rv["hidden"]
          and rv["tag"] == joystick.VIEWPORT, json.dumps(rv))
    # driving by touch with the camera off; STOP by touch ends the session
    ch.js("document.getElementById('camBtn').click()")
    time.sleep(0.3)
    check("Camera button turns the view off", ch.js("document.getElementById('cam').hidden"))
    f0 = json.loads(ch.js("JSON.stringify(window.camStats)"))["frames"]
    ch.tap(*ch.centre("#start"))
    time.sleep(1.0)
    st = rig.call("teleop_state")["result"]
    check("Start by touch", st["active"] and st["armed"], str(st.get("mode")))
    truth = rig.world.truth
    p0 = list(truth.pose)
    cx, cy = ch.centre("#pad")
    R = json.loads(ch.js("JSON.stringify(document.getElementById('pad').getBoundingClientRect())"))["width"] / 2
    ch.touch("touchStart", [(cx, cy)])
    for k in range(1, 6):
        ch.touch("touchMove", [(cx, cy - 0.19 * k * R)])
    time.sleep(1.2)
    moved = math.dist(p0[:2], truth.pose[:2])
    f1 = json.loads(ch.js("JSON.stringify(window.camStats)"))["frames"]
    check("touch drag up drives, camera off (no frames asked)", moved > 150 and f1 == f0, f"{moved:.0f} mm, frames {f0}->{f1}")
    ch.touch("touchEnd", [])
    time.sleep(0.3)
    ch.js("document.getElementById('camBtn').click()")
    ch.touch("touchStart", [ch.centre("#stop")])
    time.sleep(0.6)
    st = rig.call("teleop_state")["result"]
    ch.touch("touchEnd", [])
    check("STOP acts on the touch itself (before the finger lifts)", not st["active"] and st["ended"]["why"] == "stopped",
          str(st.get("ended")))
    time.sleep(1.0)
    check("Camera button turns it back on", json.loads(ch.js("JSON.stringify(window.camStats)"))["frames"] > f1)


def main():
    if not shutil.which("chromium"):
        print("no chromium: skipped")
        return 0
    with tempfile.TemporaryDirectory() as tmp:
        rig = Rig(tmp, (3500.0, 0.0, 180.0), args=["--max-speed", "420"])
        srv = joystick.make_server(rig.state, port=0, host="127.0.0.1")
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        ch = Chrome(Path(tmp) / "chrome")
        truth = rig.world.truth
        note = lambda: ch.js("document.getElementById('note').textContent") or ""   # noqa: E731
        try:
            ch.open(f"http://127.0.0.1:{srv.server_address[1]}/")
            time.sleep(1.5)
            check("page loads idle", "Not driving" in note(), note())
            ch.js("document.getElementById('start').click()")
            time.sleep(1.0)
            st = rig.call("teleop_state")["result"]
            check("Start: a session, armed by the page's centred stream", st["active"] and st["armed"], str(st.get("mode")))
            r = json.loads(ch.js("JSON.stringify(document.getElementById('pad').getBoundingClientRect())"))
            cx, cy, R = r["x"] + r["width"] / 2, r["y"] + r["height"] / 2, r["width"] / 2
            p0 = list(truth.pose)
            ch.mouse("mousePressed", cx, cy)
            ch.mouse("mouseMoved", cx, cy - 0.95 * R)
            time.sleep(1.5)
            moved = math.dist(p0[:2], truth.pose[:2])
            check("drag up: drives forward", moved > 250, f"{moved:.0f} mm")
            n0 = rig.log("controller.log").count("teleop event=stop ")
            ch.mouse("mouseReleased", cx, cy - 0.95 * R)
            time.sleep(0.25)
            new = [ln for ln in rig.log("controller.log").splitlines() if "teleop event=stop " in ln][n0:]
            check("let go: stops at once, why release", len(new) == 1 and "why=release" in new[0], str(new))
            h0 = truth.pose[2]
            ch.mouse("mousePressed", cx, cy)
            ch.mouse("mouseMoved", cx + 0.95 * R, cy)
            time.sleep(1.0)
            ch.mouse("mouseReleased", cx + 0.95 * R, cy)
            dh = (truth.pose[2] - h0 + 180) % 360 - 180
            check("drag right: pivots right", dh < -20, f"{dh:+.0f} deg")
            w = ch.js("document.getElementById('cam').naturalWidth")
            cs = ch.js("JSON.stringify(window.camStats)")
            check("Camera on from the start: frames from robotd shown, with their delay", w == joystick.CAMERA_WIDTH
                  and json.loads(cs)["frames"] > 3 and json.loads(cs)["lag_ms"] is not None, f"{w}, {cs[:80]}")
            link = ch.js("document.getElementById('link').textContent")
            check("link light green", link.startswith("LINK OK"), link)
            ch.js("document.querySelector('#speed button[data-k=med]').click()")
            time.sleep(0.4)
            st = rig.call("teleop_state")["result"]
            check("speed med on the page reaches robotd", st["speed"] == "med", str(st.get("speed")))
            ch.js("document.getElementById('stop').click()")
            time.sleep(0.8)
            st = rig.call("teleop_state")["result"]
            check("STOP: the session ends and the page says so", not st["active"] and st["ended"]["why"] == "stopped"
                  and "stopped" in note(), note())
            ch.js("document.getElementById('start').click()")
            time.sleep(0.8)
            check("Start again works", rig.call("teleop_state")["result"]["active"])
            ch.send("Page.navigate", {"url": "about:blank"})
            time.sleep(0.6)
            st = rig.call("teleop_state")["result"]
            check("page left: the car stays stopped (the session ends after idle_end_s)",
                  st["active"] and st["mode"] == "stopped", str(st.get("mode")))
            ch.send("Page.navigate", {"url": f"http://127.0.0.1:{srv.server_address[1]}/"})
            time.sleep(1.5)
            touch_checks(ch, rig)
            rig.call("teleop_end")
        finally:
            ch.close()
            srv.shutdown()
            srv.server_close()
            rig.close()
    print("ALL OK" if not failures else f"FAILED: {failures}")
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
