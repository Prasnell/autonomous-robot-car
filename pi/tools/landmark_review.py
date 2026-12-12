#!/usr/bin/env python3
"""Landmark review page (2026-11-23): keep, rename, merge or exclude each house-graph landmark, offline.

    python3 pi/tools/landmark_review.py --serve            # laptop browser: http://<pi>.local:8093
    python3 pi/tools/landmark_review.py build              # the reviewed graph, written beside the review file
    python3 pi/tools/landmark_review.py publish [--dry-run]

robotd is not needed and never talked to; nothing here moves the car. The page reads ~/robot_state/house_graph.json
and its mapping session (~/maps/<session>, or ~/runs/maps/<session>) for the panorama frames. Per zone it lists each
landmark (key and high-confidence ones first, the low-confidence ones in a collapsed list) with its label,
confidence, uncertainty, the panorama crops it came from and its spot on the map. Each decision is saved at once to
<session>/landmark_review.json (robot/landmarkreview.py); the recorded labels are never deleted.

build writes <session>/landmark_review_graph.json (the live graph with the review applied). publish does the same
and then, only with robotd down, backs ~/robot_state up to ~/robot_state_backups/<YYYYMMDD-HHMM>-before-landmark-review
and writes the graph (version + 1). From then on navigation and find_ball use only the kept (and renamed) landmarks.
The page's Publish button runs the same checks.
"""
import argparse
import copy
import io
import json
import math
import shutil
import signal
import socket
import stat
import subprocess
import sys
import threading
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot import housegraph, landmarkreview as lr, navigation  # noqa: E402
from robot.worldmap import write_atomic  # noqa: E402
from robot.worldmap import STATE_DIR  # noqa: E402

MAP_DIRS = (Path.home() / "maps", Path.home() / "runs" / "maps")
BACKUPS = Path.home() / "robot_state_backups"
GRAPH_OUT = "landmark_review_graph.json"
CROP_W, CROP_H = 260, 170


def robotd_running():
    r = subprocess.run(["pgrep", "-f", r"robotd\.py"], capture_output=True, text=True)
    return [p for p in r.stdout.split() if p.strip()]


def session_dir(session, dirs=MAP_DIRS):
    for d in dirs:
        if (Path(d) / str(session)).is_dir():
            return Path(d) / str(session)
    return None


class Review:
    """The live graph, its session folder and the review file; every change saved at once."""

    def __init__(self, state_dir=STATE_DIR, map_dirs=MAP_DIRS, backups=BACKUPS):
        self.state_dir, self.backups = Path(state_dir), Path(backups)
        self.lock = threading.Lock()
        self.cfg = lr.load_config()
        self.graph = housegraph.Store(self.state_dir).load()
        if self.graph is None:
            raise SystemExit(f"landmark_review: no house graph in {self.state_dir}")
        self.sess = session_dir(self.graph.get("session"), map_dirs)
        if self.sess is None:
            raise SystemExit(f"landmark_review: no mapping session folder {self.graph.get('session')} in "
                             + " or ".join(str(d) for d in map_dirs))
        self.path = self.sess / lr.FILE
        self.review = json.loads(self.path.read_text()) if self.path.exists() else lr.empty(self.graph)
        if self.review.get("schema") != lr.SCHEMA:
            raise SystemExit(f"landmark_review: {self.path} is not {lr.SCHEMA}")

    def save(self):
        self.review["updated"] = housegraph.now_iso()
        self.review["graph_version"] = self.graph.get("version")
        write_atomic(self.path, self.review)

    def decide(self, lid, d):
        with self.lock:
            before = copy.deepcopy(self.review["decisions"])
            if d is None or d.get("action") in (None, "", "undecided"):
                self.review["decisions"].pop(lid, None)
            else:
                d = lr.check_decision(self.graph, lid, d, self.review.get("new_landmarks", {}))
                d["time"] = housegraph.now_iso()
                self.review["decisions"][lid] = d
            try:
                self.build()            # refuses a merge loop or a merge into an excluded one before it is saved
            except ValueError:
                self.review["decisions"] = before
                raise
            self.save()
            return self.review["decisions"].get(lid)

    def sighting(self, key, d):
        """A sighting edit (robot/landmarkreview.py): drop it, move it to another landmark or to a new one, or None
        to put it back as recorded. Re-triangulated in the next build; saved at once."""
        with self.lock:
            before = copy.deepcopy({k: self.review.get(k, {}) for k in ("sightings", "new_landmarks")})
            edits = self.review.setdefault("sightings", {})
            new = self.review.setdefault("new_landmarks", {})
            if d is None:
                if key not in edits:
                    lr.check_sighting(self.graph, self.review, key, {"action": "drop"})   # the key must exist
                edits.pop(key, None)
            else:
                d = lr.check_sighting(self.graph, self.review, key, d)
                if d.get("new_label") is not None:
                    if not d["new_label"]:
                        raise ValueError("a new landmark needs a name")
                    n = 1
                    while f"r{n:03d}" in new:
                        n += 1
                    nid = f"r{n:03d}"
                    new[nid] = {"label": d["new_label"], "time": housegraph.now_iso()}
                    d = {"action": "move", "to": nid}
                d["time"] = housegraph.now_iso()
                edits[key] = d
            used = {e["to"] for e in edits.values() if e["action"] == "move"}
            for nid in [n for n in new if n not in used]:       # a new landmark left without sightings
                del new[nid]
            try:
                self.build()
            except ValueError:
                self.review.update(before)
                raise
            self.save()
            return edits.get(key)

    def bulk_keep(self, zone):
        """Keep every undecided landmark in a zone (the page's button)."""
        with self.lock:
            n = 0
            for lm in self.graph["landmarks"]:
                if lr.zone_of(self.graph, lm) == zone and lm["id"] not in self.review["decisions"]:
                    self.review["decisions"][lm["id"]] = {"action": "keep", "time": housegraph.now_iso()}
                    n += 1
            self.save()
            return n

    def build(self):
        return lr.apply(self.graph, self.review, file=self.path, time=housegraph.now_iso())

    def write_build(self):
        g = self.build()
        write_atomic(self.sess / GRAPH_OUT, g)
        return g

    def publish(self, dry_run=False):
        """(ok, lines). With robotd down: back up the state folder, write the reviewed graph."""
        with self.lock:
            g = self.write_build()
            live = housegraph.Store(self.state_dir).load()
            out = [f"built {self.sess / GRAPH_OUT}: " + json.dumps(g["review"]["counts"])]
            if live.get("version") != self.graph.get("version") or live.get("session") != self.graph.get("session"):
                return False, out + ["REFUSED: the live graph changed since this page loaded it; reload the page"]
            if robotd_running():
                return False, out + ["REFUSED: robotd is running; stop it first (pi/tools/demo_down.sh)"]
            if dry_run:
                return True, out + ["DRY RUN: nothing written"]
            dest = self.backups / (datetime.now().strftime("%Y%m%d-%H%M") + "-before-landmark-review")
            if dest.exists():
                return False, out + [f"REFUSED: {dest} exists already; wait a minute"]
            shutil.copytree(self.state_dir, dest, ignore=lambda d, names: [
                n for n in names if stat.S_ISSOCK((Path(d) / n).lstat().st_mode)])
            written, _ = housegraph.Store(self.state_dir).write(g)
            self.graph = written
            self.review["graph_version"] = written["version"]
            self.save()
            return True, out + [f"backup {dest}", f"wrote {self.state_dir / housegraph.FILE} version "
                                f"{written['version']}"]

    def data(self):
        """Everything the page draws: positions after the review (re-triangulated where sightings changed), every
        recorded sighting with where it went, and the flagged landmarks."""
        g, cfg = self.graph, self.cfg
        built = self.build()
        high = navigation.load()["high_confidence"]
        zones = {z["id"]: z["name"] for z in g.get("zones", [])}
        pz = lr.place_zones(g)
        edits = self.review.get("sightings", {})
        now = lr.sightings(g, self.review)
        names = {lm["id"]: lm["label"] for lm in built["landmarks"]}
        lms = []
        for lm in built["landmarks"]:
            if not (math.isfinite(lm["x_mm"]) and math.isfinite(lm["y_mm"])):
                continue
            rec = lm.get("recorded") or {}
            x0, y0 = rec.get("x_mm", lm["x_mm"]), rec.get("y_mm", lm["y_mm"])
            if not (math.isfinite(x0) and math.isfinite(y0)):
                x0, y0 = lm["x_mm"], lm["y_mm"]
            low = bool(rec.get("low_confidence", lm.get("low_confidence"))) or rec.get("conf", lm.get("conf", 0)) < high
            sights = []
            for k, sf in enumerate(lm.get("source_frames", [])):
                e = edits.get(lr.sighting_key(lm["id"], k))
                state = "own" if e is None else ("dropped" if e["action"] == "drop" else "moved")
                sights.append({"lm": lm["id"], "k": k, "place": sf.get("place"),
                               "zone": zones.get(pz.get(sf.get("place")), "no zone"), "state": state,
                               "to": e and e.get("to"), "to_label": e and names.get(e.get("to"))})
            for sgt in now.get(lm["id"], []):
                if sgt["lm"] != lm["id"]:
                    sights.append({"lm": sgt["lm"], "k": sgt["k"], "place": sgt.get("place"),
                                   "zone": zones.get(pz.get(sgt.get("place")), "no zone"), "state": "in",
                                   "from_label": names.get(sgt["lm"])})
            z = lr.zone_of(g, dict(lm, x_mm=x0, y_mm=y0)) if lm.get("source") != "review" else lr.zone_of(built, lm)
            fit = lm.get("merge_fit")
            unc0 = rec.get("uncertainty_mm", lm.get("uncertainty_mm"))
            lms.append({"id": lm["id"], "label": lr.recorded_label(lm), "x": round(x0), "y": round(y0),
                        "conf": rec.get("conf", lm.get("conf")), "unc": unc0 and round(unc0),
                        "method": rec.get("position_method", lm.get("position_method")),
                        "seen_from": lm.get("seen_from", []), "frames": len(lm.get("source_frames", [])),
                        "low": low, "key": lr.is_key(lm, cfg), "zone": z, "zone_name": zones.get(z, "no zone"),
                        "sightings": sights, "new": lm.get("source") == "review",
                        "now": None if not fit else {"x": round(lm["x_mm"]), "y": round(lm["y_mm"]),
                                                     "unc": lm.get("uncertainty_mm") and round(lm["uncertainty_mm"]),
                                                     **fit}})
        trails = []
        places = {p["id"]: p["pose"][:2] for p in g["places"]}
        for e in g["edges"]:
            if e["kind"] == "trail":
                trails.append([places[e["from"]], *e.get("polyline", []), places[e["to"]]])
        return {"session": g.get("session"), "version": g.get("version"), "review_file": str(self.path),
                "zones": [{"id": k, "name": v} for k, v in zones.items()] + [{"id": None, "name": "no zone"}],
                "landmarks": lms, "decisions": self.review["decisions"],
                "flags": lr.flags(built, g, self.review, self.cfg),
                "places": [{"id": p["id"], "x": p["pose"][0], "y": p["pose"][1]} for p in g["places"]],
                "trails": trails, "home": [0, 0], "note": self.review.get("note")}

    def crop(self, lid, k, full=False):
        """JPEG bytes: source frame k of a landmark around its point (a ring on it), or the whole frame."""
        from PIL import Image, ImageDraw
        lm = next((l for l in self.graph["landmarks"] if l["id"] == lid), None)
        if lm is None or not 0 <= k < len(lm.get("source_frames", [])):
            return None
        sf = lm["source_frames"][k]
        f = (self.sess / sf["file"]).resolve()
        if self.sess.resolve() not in f.parents or not f.is_file():
            return None
        im = Image.open(f).convert("RGB")
        W, H = im.size
        py, px = sf["point"]                        # normalised [y, x], 0 to 1000 (robot/labeling.py ray)
        x, y = px * (W - 1) / 1000, py * (H - 1) / 1000
        d = ImageDraw.Draw(im)
        d.ellipse((x - 9, y - 9, x + 9, y + 9), outline=(255, 40, 40), width=3)
        if not full:
            x0 = int(min(max(0, x - CROP_W / 2), max(0, W - CROP_W)))
            y0 = int(min(max(0, y - CROP_H / 2), max(0, H - CROP_H)))
            im = im.crop((x0, y0, x0 + CROP_W, y0 + CROP_H))
        buf = io.BytesIO()
        im.save(buf, "JPEG", quality=85)
        return buf.getvalue()


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Landmark review</title>
<style>
:root{--bg:#f6f6f3;--card:#fff;--ink:#1d1d1b;--mute:#6b6b66;--line:#dcdcd6;--keep:#2e7d32;--rename:#1565c0;
--merge:#6a1b9a;--exclude:#b3261e;--accent:#e65100}
*{box-sizing:border-box}body{margin:0;font:15px/1.4 system-ui,sans-serif;background:var(--bg);color:var(--ink)}
header{position:sticky;top:0;z-index:5;background:var(--ink);color:#fff;padding:10px 16px;display:flex;gap:16px;
align-items:center;flex-wrap:wrap}header h1{font-size:17px;margin:0}header .counts span{margin-right:10px}
header button{font:inherit;padding:5px 12px;border-radius:6px;border:0;cursor:pointer}
#msg{white-space:pre-wrap;font:12px ui-monospace,monospace;color:#ffd}
main{display:grid;grid-template-columns:minmax(0,1fr) 520px;gap:16px;padding:16px}
@media(max-width:1100px){main{grid-template-columns:1fr}#side{position:static!important}}
#side{position:sticky;top:64px;align-self:start}svg{background:#fff;border:1px solid var(--line);border-radius:8px;width:100%}
h2{font-size:18px;margin:22px 0 8px;display:flex;gap:12px;align-items:center}h2 button{font-size:12px}
.card{background:var(--card);border:1px solid var(--line);border-left:6px solid var(--line);border-radius:8px;
padding:10px 12px;margin:8px 0;display:grid;grid-template-columns:1fr auto;gap:6px 12px}
.card.sel{outline:3px solid var(--accent)}.card[data-d=keep]{border-left-color:var(--keep)}
.card[data-d=rename]{border-left-color:var(--rename)}.card[data-d=merge]{border-left-color:var(--merge)}
.card[data-d=exclude]{border-left-color:var(--exclude);opacity:.65}
.title{font-weight:650;font-size:16px}.meta{color:var(--mute);font-size:13px}.tag{display:inline-block;
font-size:11px;padding:1px 6px;border-radius:9px;background:#eee;margin-left:6px;vertical-align:middle}
.crops{grid-column:1/-1;display:flex;gap:8px;overflow-x:auto}.crops img{height:110px;border-radius:4px;cursor:zoom-in}
.sg{display:flex;flex-direction:column;gap:3px;font-size:12px;min-width:176px}.sg .cap{color:var(--mute)}
.sg button,.sg select{font:inherit;font-size:12px;padding:2px 6px}.sg.dropped img,.sg.moved img{opacity:.35}
.sg.in{background:#eef6ff;border-radius:6px;padding:2px}.now{color:var(--accent);font-weight:600;font-size:13px}
#flags{background:#fff4e5;border:1px solid #f0c890;border-radius:8px;padding:8px 12px;margin-bottom:8px}
#flags li{cursor:pointer;margin:3px 0}
.ctl{grid-column:1/-1;display:flex;gap:6px;flex-wrap:wrap;align-items:center}
.ctl button{font:inherit;font-size:13px;padding:4px 10px;border-radius:6px;border:1px solid var(--line);
background:#fafafa;cursor:pointer}.ctl button.on{color:#fff}
.ctl button.on.keep{background:var(--keep)}.ctl button.on.rename{background:var(--rename)}
.ctl button.on.merge{background:var(--merge)}.ctl button.on.exclude{background:var(--exclude)}
.ctl input,.ctl select{font:inherit;font-size:13px;padding:3px 6px}.state{font-size:13px;color:var(--mute)}
details summary{cursor:pointer;color:var(--mute);margin:8px 0}#zoom{position:fixed;inset:0;background:#000c;
display:none;align-items:center;justify-content:center;z-index:9}#zoom img{max-width:95vw;max-height:90vh}
</style></head><body>
<header><h1>Landmark review</h1><span id="sess"></span><span class="counts" id="counts"></span>
<span id="note" class="meta" style="color:#ffd"></span><button id="build">Build preview</button><button id="publish">Publish (robotd down)</button><div id="msg"></div></header>
<main><div><div id="flags"></div><div id="list"></div></div><div id="side"><svg id="map" viewBox="0 0 500 500"></svg>
<p class="meta">Map: home frame, +x right, +y up; trail grey, places blue, landmarks dots (red ring: the selected one,
with its uncertainty). Click a dot or a card.</p></div></main>
<div id="zoom" onclick="this.style.display='none'"><img></div>
<script>
let D=null,sel=null;const $=s=>document.querySelector(s);
const esc=s=>String(s??'').replace(/[&<>"]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
async function load(){D=await (await fetch('data')).json();render()}
function decision(id){return D.decisions[id]||null}
function counts(){const c={keep:0,rename:0,merge:0,exclude:0,undecided:0};for(const l of D.landmarks){
 const d=decision(l.id);c[d?d.action:'undecided']++}return c}
function render(){$('#sess').textContent=`session ${D.session}, graph v${D.version}`;$('#note').textContent=D.note||'';SUS={};
 for(const f of D.flags||[])for(const x of f.suspects)SUS[x.key]=x.why;
 const F=D.flags||[];$('#flags').innerHTML=F.length?`<b>Check these crops (${F.length}): kept landmarks whose sightings may be
 more than one object</b><ul>${F.map(f=>`<li data-id="${f.id}"><b>${esc((D.decisions[f.id]?.label)||f.label)}</b> (${f.id},
 ${esc(f.zone||'no zone')}, ${f.sightings} sightings): ${f.reasons.map(esc).join('; ')}</li>`).join('')}</ul>`:'No kept landmark flagged.';
 $('#flags').querySelectorAll('li').forEach(li=>li.onclick=()=>select(li.dataset.id,true));
 const c=counts();$('#counts').innerHTML=Object.entries(c).map(([k,v])=>`<span>${k} ${v}</span>`).join('');
 const L=$('#list');L.innerHTML='';
 for(const z of D.zones){const ls=D.landmarks.filter(l=>l.zone===z.id);if(!ls.length)continue;
  const first=ls.filter(l=>!l.low).sort((a,b)=>(b.key-a.key)||(b.conf-a.conf)||a.label.localeCompare(b.label));
  const low=ls.filter(l=>l.low).sort((a,b)=>(b.key-a.key)||(b.conf-a.conf));
  const h=document.createElement('h2');h.innerHTML=`${esc(z.name)} <span class="meta">${ls.length} landmarks</span>`;
  const b=document.createElement('button');b.textContent='Keep the undecided here';b.onclick=()=>bulk(z.id);h.append(b);
  L.append(h);for(const l of first)L.append(card(l));
  if(low.length){const det=document.createElement('details');det.innerHTML=`<summary>Low confidence (${low.length})</summary>`;
   for(const l of low)det.append(card(l));L.append(det)}}
 drawMap()}
function moveOpts(l){return `<option value="">move to...</option><option value="__new">new landmark...</option>`+
 D.landmarks.filter(o=>o.id!==l.id).sort((a,b)=>((D.decisions[b.id]?1:0)-(D.decisions[a.id]?1:0))||
 (a.zone===l.zone?0:1)-(b.zone===l.zone?0:1)||a.label.localeCompare(b.label)).map(o=>
 `<option value="${o.id}">${esc((D.decisions[o.id]?.label)||o.label)} (${o.id}, ${esc(o.zone_name)})</option>`).join('')}
let CUR=null,SUS={};
function sg(s){const key=`${s.lm}/${s.k}`,why=SUS[key],cap=`${esc(s.place||'?')} · ${esc(s.zone)}`+
 (why?`<br><b style="color:#b3261e">check: ${esc(why)}</b>`:'');
 let ctl='';if(s.state==='own')ctl=`<button data-a="drop" data-key="${key}">Not this object</button>
  <button data-a="movebtn" data-key="${key}">Move to...</button>`;
 else if(s.state==='dropped')ctl=`<span>dropped</span><button data-a="reset" data-key="${key}">Put back</button>`;
 else if(s.state==='moved')ctl=`<span>moved to ${esc(s.to_label||s.to)}</span><button data-a="reset" data-key="${key}">Put back</button>`;
 else ctl=`<span>from ${esc(s.from_label||s.lm)} (${s.lm})</span><button data-a="reset" data-key="${key}">Send back</button>`;
 return `<div class="sg ${s.state}"${why?' style="outline:3px solid #b3261e;border-radius:4px"':''}><img loading="lazy" src="crop/${s.lm}/${s.k}" data-src="frame/${s.lm}/${s.k}">
 <span class="cap">${cap}</span>${ctl}</div>`}
async function sighting(key,edit){const r=await post('sighting',{key,edit});if(!r.ok){alert(r.detail||r.error);return}await load()}
function card(l){CUR=l;const d=decision(l.id),el=document.createElement('div');el.className='card'+(sel===l.id?' sel':'');
 el.id='c_'+l.id;el.dataset.d=d?d.action:'';
 const others=D.landmarks.filter(o=>o.id!==l.id).sort((a,b)=>(a.zone===l.zone?0:1)-(b.zone===l.zone?0:1)
   ||a.label.localeCompare(b.label));
 const shown=d&&d.action==='rename'?`${esc(d.label)} <span class="meta">(recorded: ${esc(l.label)})</span>`:esc(l.label);
 el.innerHTML=`<div><div class="title">${shown}${l.key?'<span class="tag">key</span>':''}${l.low?'<span class="tag">low</span>':''}</div>
 <div class="meta">${l.id} · conf ${l.conf} · ${l.unc?'±'+(l.unc/1000).toFixed(2)+' m':'no uncertainty'} · ${esc(l.method||'')}
 · seen from ${l.seen_from.join(', ')||'-'} · at ${(l.x/1000).toFixed(2)}, ${(l.y/1000).toFixed(2)} m</div></div>
 <div class="state">${!d&&l.new?'kept (new landmark)':d?esc(d.action+(d.into?' into '+d.into:'')+(d.role==='destination'?', destination only':'')
   +(d.zone?', zone '+(D.zones.find(z=>z.id===d.zone)||{}).name:'')):'undecided'}</div>
 ${l.now?`<div class="now" style="grid-column:1/-1">now at ${(l.now.x/1000).toFixed(2)}, ${(l.now.y/1000).toFixed(2)} m
 ${l.now.unc?'±'+(l.now.unc/1000).toFixed(2)+' m':''} (${esc(l.now.method)}, ${l.now.rays_used} of ${l.now.rays} rays)</div>`:''}
 <div class="crops">${l.sightings.map(sg).join('')||'<span class="meta">no frames</span>'}</div>
 <div class="ctl"><button class="keep">Keep</button><input placeholder="new name" size="16" value="${d&&d.label?esc(d.label):''}">
 <button class="rename">Rename</button><select><option value="">merge into...</option>${others.map(o=>
 `<option value="${o.id}" ${d&&d.into===o.id?'selected':''}>${esc((D.decisions[o.id]?.label)||o.label)} (${o.id}, ${esc(o.zone_name)})</option>`).join('')}</select>
 <button class="merge">Merge</button><button class="exclude">Exclude</button><button class="undo">Undecided</button>
 <label class="meta" title="go_to_landmark yes, find_ball no"><input type="checkbox" class="dest" ${d&&d.role==='destination'?'checked':''}
 ${d&&(d.action==='keep'||d.action==='rename')?'':'disabled'}> destination only</label></div>`;
 for(const a of ['keep','rename','merge','exclude'])if(d&&d.action===a)el.querySelector('button.'+a).classList.add('on');
 const extra=()=>({role:d&&d.role,zone:d&&d.zone});
 el.querySelector('.keep').onclick=()=>decide(l.id,{action:'keep',...extra()});
 el.querySelector('.rename').onclick=()=>decide(l.id,{action:'rename',label:el.querySelector('input').value,...extra()});
 el.querySelector('.dest').onchange=e=>decide(l.id,{...d,role:e.target.checked?'destination':null});
 el.querySelector('.merge').onclick=()=>decide(l.id,{action:'merge',into:el.querySelector('select').value});
 el.querySelector('.exclude').onclick=()=>decide(l.id,{action:'exclude'});
 el.querySelector('.undo').onclick=()=>decide(l.id,null);
 el.querySelectorAll('.crops img').forEach(i=>i.onclick=e=>{e.stopPropagation();$('#zoom img').src=i.dataset.src;
  $('#zoom').style.display='flex'});
 el.querySelectorAll('.sg [data-a]').forEach(c=>{const key=c.dataset.key;
  if(c.dataset.a==='drop')c.onclick=e=>{e.stopPropagation();sighting(key,{action:'drop'})};
  if(c.dataset.a==='reset')c.onclick=e=>{e.stopPropagation();sighting(key,null)};
  if(c.dataset.a==='movebtn')c.onclick=e=>{e.stopPropagation();   // the list only when asked (140 landmarks each)
   const sel=document.createElement('select');sel.innerHTML=moveOpts(l);c.replaceWith(sel);sel.focus();
   sel.onclick=e=>e.stopPropagation();sel.onchange=()=>{const v=sel.value;if(!v)return;
    if(v==='__new'){const n=prompt('Name of the new landmark this sighting shows:');if(!n){sel.value='';return}
     sighting(key,{action:'move',new_label:n})}else sighting(key,{action:'move',to:v})}}});
 el.onclick=e=>{if(e.target.closest('.ctl'))return;select(l.id)};return el}
function select(id,scroll){sel=id;document.querySelectorAll('.card.sel').forEach(c=>c.classList.remove('sel'));
 const c=document.getElementById('c_'+id);if(c){c.classList.add('sel');const det=c.closest('details');if(det)det.open=true;
 if(scroll)c.scrollIntoView({block:'center',behavior:'smooth'})}drawMap()}
async function post(path,body){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify(body||{})});return r.json()}
async function decide(id,d){const r=await post('decide',{id,decision:d});if(!r.ok){alert(r.detail||r.error);return}
 if(r.decision)D.decisions[id]=r.decision;else delete D.decisions[id];sel=id;render()}
async function bulk(z){const r=await post('bulk_keep',{zone:z});if(r.ok)await load()}
$('#build').onclick=async()=>{const r=await post('build');$('#msg').textContent=(r.lines||[r.detail||r.error]).join('\n')};
$('#publish').onclick=async()=>{if(!confirm('Publish the reviewed graph to ~/robot_state? robotd must be down.'))return;
 const r=await post('publish');$('#msg').textContent=(r.lines||[r.detail||r.error]).join('\n');if(r.ok)await load()};
function drawMap(){const LM=D.landmarks.map(l=>l.now?{...l,x:l.now.x,y:l.now.y,unc:l.now.unc}:l);
 const s=$('#map'),pts=[...D.places.map(p=>[p.x,p.y]),...LM.map(l=>[l.x,l.y])];
 const xs=pts.map(p=>p[0]),ys=pts.map(p=>p[1]),x0=Math.min(...xs)-500,x1=Math.max(...xs)+500,y0=Math.min(...ys)-500,
 y1=Math.max(...ys)+500,k=480/Math.max(x1-x0,y1-y0),X=x=>10+(x-x0)*k,Y=y=>490-(y-y0)*k;let h='';
 for(const t of D.trails)h+=`<polyline fill="none" stroke="#c8c8c2" stroke-width="2" points="${t.map(p=>X(p[0])+','+Y(p[1])).join(' ')}"/>`;
 for(const p of D.places)h+=`<circle cx="${X(p.x)}" cy="${Y(p.y)}" r="3" fill="#1565c0"><title>${p.id}</title></circle>`;
 h+=`<rect x="${X(0)-5}" y="${Y(0)-5}" width="10" height="10" fill="#e65100"><title>home tag 10</title></rect>`;
 const col={keep:'#2e7d32',rename:'#1565c0',merge:'#6a1b9a',exclude:'#b3261e'};
 for(const l of LM){const d=decision(l.id),c=d?col[d.action]:'#555';
  h+=`<circle class="lm" data-id="${l.id}" cx="${X(l.x)}" cy="${Y(l.y)}" r="${l.low?3:4.5}" fill="${l.low?'#fff':c}" stroke="${c}"
  stroke-width="1.5" style="cursor:pointer"><title>${esc((d&&d.label)||l.label)} (${l.id})</title></circle>`}
 const L=LM.find(l=>l.id===sel);if(L){if(L.unc)h+=`<circle cx="${X(L.x)}" cy="${Y(L.y)}" r="${L.unc*k}" fill="#e6510018" stroke="#e65100"/>`;
  h+=`<circle cx="${X(L.x)}" cy="${Y(L.y)}" r="9" fill="none" stroke="#d00" stroke-width="2.5"/>
  <text x="${X(L.x)+12}" y="${Y(L.y)-10}" font-size="13" font-weight="600">${esc((decision(L.id)?.label)||L.label)}</text>`}
 h+=`<line x1="20" y1="480" x2="${20+1000*k}" y2="480" stroke="#000" stroke-width="2"/><text x="20" y="474" font-size="11">1 m</text>`;
 s.innerHTML=h;s.querySelectorAll('.lm').forEach(c=>c.onclick=()=>select(c.dataset.id,true))}
load();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    review = None

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, d):
        self._send(200, json.dumps(d).encode(), "application/json")

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/":
            return self._send(200, PAGE.encode(), "text/html; charset=utf-8")
        if u.path == "/data":
            return self._json(self.review.data())
        for prefix, full in (("/crop/", False), ("/frame/", True)):
            if u.path.startswith(prefix):
                lid, _, k = unquote(u.path[len(prefix):]).partition("/")
                try:
                    jpg = self.review.crop(lid, int(k), full)
                except (ValueError, OSError):
                    jpg = None
                if jpg is None:
                    return self._send(404, b"not found", "text/plain")
                return self._send(200, jpg, "image/jpeg")
        self._send(404, b"not found", "text/plain")

    def do_POST(self):
        path = urlparse(self.path).path
        try:
            n = int(self.headers.get("Content-Length") or 0)
            if n > 8192:
                raise ValueError("request too long")
            b = json.loads(self.rfile.read(n) or b"{}")
            if path == "/decide":
                return self._json({"ok": True, "decision": self.review.decide(b.get("id"), b.get("decision"))})
            if path == "/sighting":
                return self._json({"ok": True, "edit": self.review.sighting(str(b.get("key")), b.get("edit"))})
            if path == "/bulk_keep":
                return self._json({"ok": True, "kept": self.review.bulk_keep(b.get("zone"))})
            if path == "/build":
                g = self.review.write_build()
                return self._json({"ok": True, "lines": [f"built {self.review.sess / GRAPH_OUT}",
                                                         json.dumps(g["review"]["counts"])]})
            if path == "/publish":
                ok, lines = self.review.publish()
                return self._json({"ok": ok, "lines": lines})
        except ValueError as e:
            return self._json({"ok": False, "error": "bad_args", "detail": str(e)})
        self._send(404, b"not found", "text/plain")


def make_server(review, port, host="0.0.0.0"):
    srv = ThreadingHTTPServer((host, port), type("ReviewHandler", (Handler,), {"review": review}))
    srv.daemon_threads = True
    return srv


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", nargs="?", choices=("build", "publish"))
    ap.add_argument("--serve", action="store_true", help="serve the review page")
    ap.add_argument("--http-port", type=int)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--state-dir", default=str(STATE_DIR))
    ap.add_argument("--backups", default=str(BACKUPS))
    ap.add_argument("--dry-run", action="store_true", help="publish: every check, no backup and no write")
    args = ap.parse_args(argv)
    review = Review(args.state_dir, backups=args.backups)
    if args.command == "build":
        g = review.write_build()
        print(f"wrote {review.sess / GRAPH_OUT}: " + json.dumps(g["review"]["counts"]))
        return 0
    if args.command == "publish":
        ok, lines = review.publish(dry_run=args.dry_run)
        print("\n".join(lines))
        return 0 if ok else 1
    if not args.serve:
        ap.error("give --serve, build or publish")
    port = args.http_port or review.cfg["http_port"]
    try:
        srv = make_server(review, port, args.host)
    except OSError as e:
        print(f"port {port} is not free ({e.strerror}): use --http-port", file=sys.stderr)
        return 1
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    print(f"Reviewing {len(review.graph['landmarks'])} landmarks of session {review.graph.get('session')} "
          f"(graph v{review.graph.get('version')}); decisions go to {review.path}")
    print(f"Open on the laptop: http://{socket.gethostname()}.local:{port}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
