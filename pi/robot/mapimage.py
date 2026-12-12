"""map.png of a mapping session (semantic stage 4): the trail coloured by the Pi's Wi-Fi signal, the numbered places
with a tick for the heading at capture, the tags with their positions (the home tag at the origin, each anchor's
estimate with its spread as a circle), a 1 m grid, a scale and a legend. OpenCV only (robotd's Python has no
matplotlib).

Colours: the light chart surface and inks of the shared palette; the Wi-Fi strength is magnitude, so one hue (blue)
from light (weak) to dark (strong); rows with no Wi-Fi reading are grey. Places in primary ink, tags in orange.
"""

import math

import numpy as np

SURFACE = (251, 252, 252)          # BGR of #fcfcfb
INK = (11, 11, 11)
INK2 = (78, 81, 82)                # #52514e
MUTED = (129, 135, 137)            # #898781
GRID = (217, 224, 225)             # #e1e0d9
NO_WIFI = (195, 194, 195)
TAG = (52, 104, 235)               # #eb6834 orange, BGR
TAG_FAIL = (129, 135, 137)
RAMP = ["#86b6ef", "#6da7ec", "#5598e7", "#3987e5", "#2a78d6", "#256abf", "#1c5cab", "#184f95", "#104281",
        "#0d366b"]                 # sequential blue, steps 250 to 700 (250 is the lightest that clears 2:1)
MARGIN_M = 0.8


def _bgr(hexs):
    h = hexs.lstrip("#")
    return int(h[4:6], 16), int(h[2:4], 16), int(h[0:2], 16)


def ramp(f):
    f = max(0.0, min(1.0, f))
    return _bgr(RAMP[min(len(RAMP) - 1, int(f * len(RAMP)))])


def wifi_at(wifi, t):
    """The Wi-Fi row nearest in time to t (within 3 s), its dBm or None."""
    best = None
    lo, hi = 0, len(wifi)
    while lo < hi:
        mid = (lo + hi) // 2
        if wifi[mid]["t"] < t:
            lo = mid + 1
        else:
            hi = mid
    for i in (lo - 1, lo):
        if 0 <= i < len(wifi) and wifi[i].get("dbm") is not None and abs(wifi[i]["t"] - t) <= 3000:
            if best is None or abs(wifi[i]["t"] - t) < abs(best["t"] - t):
                best = wifi[i]
    return None if best is None else best["dbm"]


def render(graph, sess, cfg, title=""):
    """The map as a BGR image (numpy array)."""
    import cv2
    trail, wifi = sess["trail"], [w for w in sess["wifi"] if w.get("t") is not None]
    pts = [(r["x"], r["y"]) for r in trail] + [(0, 0)]
    pts += [(p["pose"][0], p["pose"][1]) for p in graph["places"]]
    pts += [(t["x_mm"], t["y_mm"]) for t in graph["tags"] if t.get("x_mm") is not None]
    xs, ys = [p[0] / 1000 for p in pts], [p[1] / 1000 for p in pts]
    x0, x1 = min(xs) - MARGIN_M, max(xs) + MARGIN_M
    y0, y1 = min(ys) - MARGIN_M, max(ys) + MARGIN_M
    k = cfg["image_px_per_m"]
    legend_h = 70
    W = max(480, int((x1 - x0) * k))
    H = int((y1 - y0) * k) + legend_h
    img = np.full((H, W, 3), SURFACE, np.uint8)

    def px(x_mm, y_mm):                         # home frame: x right, y up on the image
        return int(round((x_mm / 1000 - x0) * k)), int(round((y1 - y_mm / 1000) * k))

    for gx in range(math.ceil(x0), math.floor(x1) + 1):
        cv2.line(img, px(gx * 1000, y0 * 1000), px(gx * 1000, y1 * 1000), GRID, 1)
    for gy in range(math.ceil(y0), math.floor(y1) + 1):
        cv2.line(img, px(x0 * 1000, gy * 1000), px(x1 * 1000, gy * 1000), GRID, 1)
    lo, hi = cfg["wifi_weak_dbm"], cfg["wifi_strong_dbm"]
    for a, b in zip(trail, trail[1:]):
        if b.get("fixed") or b["t"] - a["t"] > 2000:
            continue                            # a tag correction's jump, or a gap: no line
        d = wifi_at(wifi, b["t"]) if wifi else None
        col = NO_WIFI if d is None else ramp((d - lo) / (hi - lo))
        cv2.line(img, px(a["x"], a["y"]), px(b["x"], b["y"]), col, 2, cv2.LINE_AA)
    font = cv2.FONT_HERSHEY_SIMPLEX
    for t in graph["tags"]:
        if t.get("x_mm") is None:
            continue
        c = px(t["x_mm"], t["y_mm"])
        col = TAG if t["role"] == "home" or t.get("ok") else TAG_FAIL
        if t.get("spread_mm"):
            cv2.circle(img, c, max(3, int(t["spread_mm"] / 1000 * k)), col, 1, cv2.LINE_AA)
        if t.get("heading_deg") is not None:
            hr = math.radians(t["heading_deg"])
            cv2.line(img, c, px(t["x_mm"] + 300 * math.cos(hr), t["y_mm"] + 300 * math.sin(hr)), col, 2, cv2.LINE_AA)
        cv2.rectangle(img, (c[0] - 5, c[1] - 5), (c[0] + 5, c[1] + 5), col, -1)
        label = f"tag {t['id']}" + (" home" if t["role"] == "home" else
                                    f" {t['spread_mm']:.0f} mm" if t.get("spread_mm") is not None else "")
        cv2.putText(img, label, (c[0] + 8, c[1] - 8), font, 0.45, INK2, 1, cv2.LINE_AA)
    for n, p in enumerate(graph["places"], 1):
        c = px(p["pose"][0], p["pose"][1])
        hr = math.radians(p["pose"][2])
        cv2.line(img, c, px(p["pose"][0] + 250 * math.cos(hr), p["pose"][1] + 250 * math.sin(hr)), INK, 2, cv2.LINE_AA)
        cv2.circle(img, c, 10, SURFACE, -1, cv2.LINE_AA)
        cv2.circle(img, c, 10, INK, 2 if p.get("frame") == "home" else 1, cv2.LINE_AA)
        s = str(n)
        (tw, th), _ = cv2.getTextSize(s, font, 0.4, 1)
        cv2.putText(img, s, (c[0] - tw // 2, c[1] + th // 2), font, 0.4, INK, 1, cv2.LINE_AA)
    # legend: the Wi-Fi ramp, the scale bar, the title
    ly = H - legend_h + 18
    cv2.putText(img, title, (12, ly), font, 0.45, INK, 1, cv2.LINE_AA)
    by = ly + 14
    for i in range(160):
        cv2.line(img, (12 + i, by), (12 + i, by + 10), ramp(i / 159), 1)
    cv2.putText(img, f"Wi-Fi {lo} dBm", (12, by + 26), font, 0.4, MUTED, 1, cv2.LINE_AA)
    cv2.putText(img, f"{hi}", (150, by + 26), font, 0.4, MUTED, 1, cv2.LINE_AA)
    cv2.line(img, (200, by + 5), (220, by + 5), NO_WIFI, 2)
    cv2.putText(img, "no reading", (226, by + 10), font, 0.4, MUTED, 1, cv2.LINE_AA)
    sx = W - 12 - int(k)
    cv2.line(img, (sx, by + 5), (W - 12, by + 5), INK2, 2)
    cv2.putText(img, "1 m", (sx, by + 24), font, 0.4, MUTED, 1, cv2.LINE_AA)
    return img


def save(path, graph, sess, cfg, title=""):
    import cv2
    img = render(graph, sess, cfg, title)
    if not cv2.imwrite(str(path), img):
        raise OSError(f"could not write {path}")
    return img.shape[1], img.shape[0]


# ---------------------------------------------------------------- before and after (semantic stage 5)
RAW = (43, 130, 217)               # BGR of #d9822b, the recorded trail (robotd's pose)
FIXED = (171, 92, 28)              # BGR of #1c5cab, the corrected trail


def render_compare(sess, raw, fixed, places, report, cfg, extra=()):
    """The recorded trail and the corrected trail in two colours, the places where they were and where they are now
    (a thin line between), the anchors' corrected estimates with their 1-sigma ellipse, and the numbers."""
    import cv2
    rows = sorted(sess["trail"], key=lambda r: r["t"])
    pts = [(p[0], p[1]) for p in raw] + [(p[0], p[1]) for p in fixed] + [(0, 0)]
    for s, tr in extra:
        pts += [(p[0], p[1]) for p in tr]
    tags = [(int(i), a) for i, a in report["anchors"].items() if a.get("n")]
    pts += [(a["x_mm"], a["y_mm"]) for _, a in tags]
    xs, ys = [p[0] / 1000 for p in pts], [p[1] / 1000 for p in pts]
    x0, x1 = min(xs) - MARGIN_M, max(xs) + MARGIN_M
    y0, y1 = min(ys) - MARGIN_M, max(ys) + MARGIN_M
    k = cfg["image_px_per_m"]
    legend_h = 110
    W = max(560, int((x1 - x0) * k))
    H = int((y1 - y0) * k) + legend_h
    img = np.full((H, W, 3), SURFACE, np.uint8)

    def px(x_mm, y_mm):
        return int(round((x_mm / 1000 - x0) * k)), int(round((y1 - y_mm / 1000) * k))

    for gx in range(math.ceil(x0), math.floor(x1) + 1):
        cv2.line(img, px(gx * 1000, y0 * 1000), px(gx * 1000, y1 * 1000), GRID, 1)
    for gy in range(math.ceil(y0), math.floor(y1) + 1):
        cv2.line(img, px(x0 * 1000, gy * 1000), px(x1 * 1000, gy * 1000), GRID, 1)

    def poly(tr, ts, col, w):
        for i in range(1, len(tr)):
            if ts is not None and ts[i] - ts[i - 1] > 2000:
                continue
            cv2.line(img, px(tr[i - 1][0], tr[i - 1][1]), px(tr[i][0], tr[i][1]), col, w, cv2.LINE_AA)
    ts = [r["t"] for r in rows]
    # the recorded trail jumps at tag corrections: no line across a jump
    for i in range(1, len(rows)):
        if rows[i].get("fixed") or ts[i] - ts[i - 1] > 2000:
            continue
        cv2.line(img, px(raw[i - 1][0], raw[i - 1][1]), px(raw[i][0], raw[i][1]), RAW, 2, cv2.LINE_AA)
    poly(fixed, ts, FIXED, 2)
    for s, tr in extra:
        st = [r["t"] for r in sorted(s["trail"], key=lambda r: r["t"])]
        poly(tr, st, FIXED, 1)
    font = cv2.FONT_HERSHEY_SIMPLEX
    # home tag
    c = px(0, 0)
    cv2.rectangle(img, (c[0] - 5, c[1] - 5), (c[0] + 5, c[1] + 5), TAG, -1)
    cv2.line(img, c, px(300, 0), TAG, 2, cv2.LINE_AA)
    cv2.putText(img, f"tag {report['home_tag']} home", (c[0] + 8, c[1] - 8), font, 0.45, INK2, 1, cv2.LINE_AA)
    raw_est = (sess["info"].get("report") or {}).get("anchors", {})
    for i, a in tags:
        c = px(a["x_mm"], a["y_mm"])
        col = TAG if a.get("ok") else TAG_FAIL
        r0 = raw_est.get(str(i))
        if r0 and r0.get("x_mm") is not None:   # the Finish estimate (raw): a hollow square and a line to the new one
            cr = px(r0["x_mm"], r0["y_mm"])
            cv2.line(img, cr, c, MUTED, 1, cv2.LINE_AA)
            cv2.rectangle(img, (cr[0] - 4, cr[1] - 4), (cr[0] + 4, cr[1] + 4), MUTED, 1)
        C = np.array(a["cov_xy"], float)
        ev, evec = np.linalg.eigh(C)
        ax = (max(2, int(math.sqrt(max(ev[1], 0)) / 1000 * k)), max(2, int(math.sqrt(max(ev[0], 0)) / 1000 * k)))
        ang = -math.degrees(math.atan2(evec[1, 1], evec[0, 1]))
        cv2.ellipse(img, c, ax, ang, 0, 360, col, 1, cv2.LINE_AA)
        if a.get("heading_measured"):
            hr = math.radians(a["heading_deg"])
            cv2.line(img, c, px(a["x_mm"] + 300 * math.cos(hr), a["y_mm"] + 300 * math.sin(hr)), col, 2, cv2.LINE_AA)
        cv2.rectangle(img, (c[0] - 5, c[1] - 5), (c[0] + 5, c[1] + 5), col, -1)
        cv2.putText(img, f"tag {i} +/-{a['sd_mm']:.0f} mm", (c[0] + 8, c[1] - 8), font, 0.45, INK2, 1, cv2.LINE_AA)
    for n, p in enumerate(places, 1):
        if p.get("pose_raw"):
            cr = px(p["pose_raw"][0], p["pose_raw"][1])
            cv2.circle(img, cr, 4, RAW, -1, cv2.LINE_AA)
            cv2.line(img, cr, px(p["pose"][0], p["pose"][1]), MUTED, 1, cv2.LINE_AA)
        c = px(p["pose"][0], p["pose"][1])
        hr = math.radians(p["pose"][2])
        cv2.line(img, c, px(p["pose"][0] + 250 * math.cos(hr), p["pose"][1] + 250 * math.sin(hr)), INK, 2, cv2.LINE_AA)
        cv2.circle(img, c, 10, SURFACE, -1, cv2.LINE_AA)
        cv2.circle(img, c, 10, INK, 1, cv2.LINE_AA)
        s = str(n)
        (tw, th), _ = cv2.getTextSize(s, font, 0.4, 1)
        cv2.putText(img, s, (c[0] - tw // 2, c[1] + th // 2), font, 0.4, INK, 1, cv2.LINE_AA)
    # legend
    v = report["validation"]
    lc0, lch = v["loop_closure"]["before"], v["loop_closure"]["after_held_out"]
    s0, s1 = v["separation"]["before"], v["separation"]["after"]
    ly = H - legend_h + 18
    cv2.putText(img, f"map validation {report['session']}" + (f" + {len(report['anchor_sessions'])} anchor pass(es)"
                if report["anchor_sessions"] else ""), (12, ly), font, 0.45, INK, 1, cv2.LINE_AA)
    cv2.line(img, (12, ly + 16), (40, ly + 16), RAW, 3)
    cv2.putText(img, "recorded (robotd's pose)" + (f": loop closure {lc0['dist_mm']} mm, {lc0['dh_deg']} deg"
                if lc0.get("reported") else "") + (f"; repeat passes p90 {s0['p90_mm']} mm" if s0.get("n") else ""),
                (46, ly + 20), font, 0.4, INK2, 1, cv2.LINE_AA)
    cv2.line(img, (12, ly + 36), (40, ly + 36), FIXED, 3)
    cv2.putText(img, "corrected" + (f": loop closure {lch['dist_mm']} mm, {lch['dh_deg']} deg (tag {report['home_tag']}"
                " return held out)" if lch.get("reported") else "") + (f"; repeat passes p90 {s1['p90_mm']} mm"
                                                                       if s1.get("n") else ""),
                (46, ly + 40), font, 0.4, INK2, 1, cv2.LINE_AA)
    cv2.putText(img, "anchors: corrected estimate, 1-sigma ellipse, facing; grey square = the Finish estimate",
                (12, ly + 62), font, 0.4, MUTED, 1, cv2.LINE_AA)
    sx = W - 12 - int(k)
    cv2.line(img, (sx, ly + 80), (W - 12, ly + 80), INK2, 2)
    cv2.putText(img, "1 m", (sx, ly + 98), font, 0.4, MUTED, 1, cv2.LINE_AA)
    return img


def save_compare(path, sess, raw, fixed, places, report, cfg, extra=()):
    import cv2
    img = render_compare(sess, raw, fixed, places, report, cfg, extra)
    if not cv2.imwrite(str(path), img):
        raise OSError(f"could not write {path}")
    return img.shape[1], img.shape[0]
