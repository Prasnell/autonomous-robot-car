"""Voice status calls for robotd (stage 09's voice task): Piper, en_GB northern_english_male medium.

A robotd subscriber (Robotd.subscribe). robotd only ever puts events into a bounded queue without waiting, and
everything here runs on the Speaker's own two threads, so speech can never stall the control loop:

  events thread   robotd event -> phrase (PHRASES), repeats rate-limited, into the speech queue
  speech thread   phrase -> wav (Piper helper process, model loaded once) -> run_dir/voice/<t_pi>_<event>.wav,
                  then played with aplay when a USB sound device is present

The speech queue holds SPEECH_QUEUE phrases. When it is full a new normal phrase is dropped; a safety phrase
(watchdog, Tier 0, link lost) pushes out the oldest waiting phrase instead. Every phrase said or dropped is a line
in run_dir/voice.log: `<t_pi> say|drop event=... text="..." ...`.

Announced: mode changes (REMOTE at start, AUTO), latched faults (watchdog, drive board reset, serial lost, the drive
board's failsafe), the drive board gone silent (esp32_silent, "Motor controller not responding, cut power.", repeated),
Tier 0 stops (near, stale), behavior start and finish, dock start / done / failed, shutdown, and any text a
model asks for with speak (MCP tool, stage 11).

go_home says only "Heading home." at its start (decided 2026-10-25, demo): the voice remote reads the result out,
so the car stays quiet about the docking and the finish and the two voices never overlap. Safety phrases (Tier 0,
latched faults, shutdown) are still said during go_home.
"""

import json
import math
import os
import queue
import re
import subprocess
import threading
import time
import wave
from pathlib import Path

PIPER_PYTHON = Path.home() / "venvs" / "piper" / "bin" / "python"
MODELS = Path.home() / "models" / "piper"
MODEL = MODELS / "en_GB-northern_english_male-medium.onnx"
CONFIG = Path(__file__).resolve().parents[1] / "config" / "voice.yaml"
WORKER = Path(__file__).resolve().parent / "piper_worker.py"
SPEECH_QUEUE = 4
REPEAT_S = 5.0                  # the same phrase key at most once in this long (Tier 0 bursts)
SYNTH_TIMEOUT_S = 10.0
PLAY_TIMEOUT_S = 15.0
QUIET_GO_HOME = ("behavior_end", "dock_start", "dock_done", "dock_failed")
# Voice tasks read these behaviours' results out, and the strategist speaks the plan once: robotd says nothing of its
# own while they run (2026-10-31). Tier 0 and faults still speak.
QUIET_BEHAVIORS = ("scan_360", "approach_object", "find_ball", "look_round")   # look_round: the request's own words
# find_ball's celebration: a happy tune synthesised here (no bundled sound file, nothing to license), then the
# words. Played like speech: the same queue, aplay and the quiet-hours cap. 2026-11-17: three notes (too short to
# notice, 2026-11-23); now about 5 s: three rising arpeggios (C, D minor, E minor), a run up the scale and a held
# bright C major chord to end on.
CHIME_KEY = "chime"
_C5 = 523.25


def _hz(semis):
    return _C5 * 2 ** (semis / 12)


# (semitones above C5 or a tuple for a chord, seconds); None: a rest
TUNE = ([(0, .15), (4, .15), (7, .15), (12, .22), (None, .05),
         (2, .15), (5, .15), (9, .15), (14, .22), (None, .05),
         (4, .15), (7, .15), (11, .15), (16, .22), (None, .05)]
        + [(n, .1) for n in (5, 7, 9, 11, 12, 14, 16, 17)]
        + [(19, .16), (None, .04), ((12, 16, 19, 24), 1.7)])
CHIME_NOTES_HZ = tuple(_hz(n) for n, _ in TUNE[:4])     # the opening, rising
CHIME_LEVEL = 0.3                            # of full scale, before the mixer
CHIME_RATE = 22050
FOUND_WORDS = "Found it!"
MOVED_WORDS = "I've been moved. I'll look for home before I drive."


def _words(name):
    return str(name).replace("_", " ")


def phrase_for(ev):
    """(text, key, urgent) for a robotd event, or None if it is not announced."""
    e = ev.get("event")
    if e == "mode":
        m = str(ev.get("mode"))
        if m == "REMOTE" and ev.get("by") == "robotd":
            return "Remote mode. Ready.", "mode", False
        if m == "AUTO":
            return "Auto mode.", "mode", False
        return None                              # IDLE by robotd: shutdown says it; resets come as latched
    if e == "latched":
        why = ev.get("why")
        if why == "esp32_silent":
            return None                          # the esp32_silent event says it (below), and repeats it
        text = {"watchdog": "Watchdog stop. I have lost the link from the Pi, so the motors are off.",
                "esp32_failsafe": "Motor failsafe. The drive board stalled and cut the motors. Motion is off.",
                "esp32_mode_change": "The drive board has reset. Motion is off until I am restarted.",
                "serial_error": "Serial link lost. Motion is off."}.get(why, f"Fault: {_words(why)}. Motion is off.")
        return text, f"latched_{why}", True
    if e == "moved":                             # 2026-12-06: set down somewhere else, the pose unanchored (liftwatch)
        return MOVED_WORDS, "moved", False
    if e == "esp32_silent":                      # 2026-12-06: robotd cannot stop the motors; the person can
        return "Motor controller not responding, cut power.", "esp32_silent", True
    if e == "tier0":
        if ev.get("why") == "stale":
            return "Distance sensor stalled. Stopped.", "tier0_stale", True
        return "Obstacle. Stopped.", "tier0_near", True
    if e == "behavior_start" and ev.get("name") == "teleop":      # the phone joystick (stage 3)
        return "Joystick on.", "b_teleop", False
    if e == "behavior_end" and ev.get("name") == "teleop":
        r = str(ev.get("result", "end"))
        return ("Joystick off." if r in ("end", "idle", "taken_over") else f"Joystick off: {_words(r)}."), "be_teleop", False
    if e == "behavior_start" and ev.get("name") == "go_home":
        return "Heading home.", "b_go_home", False
    if e in QUIET_GO_HOME and ev.get("name") == "go_home":
        return None                              # the remote reads go_home's result
    if e in ("behavior_start",) + QUIET_GO_HOME and ev.get("name") in QUIET_BEHAVIORS:
        return None
    if e == "behavior_start":
        return f"Starting {_words(ev.get('name'))}.", f"b_{ev.get('name')}", False
    if e == "behavior_end":
        r = str(ev.get("result", "done"))
        if r in ("done", "ok"):
            return f"{_words(ev.get('name')).capitalize()} finished.", f"be_{ev.get('name')}", False
        return f"{_words(ev.get('name')).capitalize()} stopped: {_words(r)}.", f"be_{ev.get('name')}", False
    if e == "dock_start":
        t = ev.get("target")
        return (f"Docking on the {_words(t)}." if t else "Docking."), "dock", False
    if e == "dock_done":
        g = ev.get("gap_mm")
        return (f"Docked, {int(float(g))} millimetres away." if g not in (None, "") else "Docked."), "dock_end", False
    if e == "dock_failed":
        return f"Docking failed: {_words(ev.get('why', 'unknown'))}.", "dock_end", True
    if e == "shutdown":
        return "Shutting down.", "shutdown", True
    if e == "ball_found":
        return FOUND_WORDS, "ball_found", False
    if e == "speak":                             # a model's speak(text), through robotd's control socket
        t = str(ev.get("text", "")).strip()
        return (t, f"speak:{t}", False) if t else None
    return None


def tune_samples(tune=TUNE, level=CHIME_LEVEL, rate=CHIME_RATE):
    """The found tune as floats (peak = level): each note a bright tone (the first four harmonics) with a 6 ms
    attack, ringing on under the next note; the final chord with a slow decay and a little vibrato."""
    import numpy as np
    total = sum(d for _, d in tune) + 0.3
    out = np.zeros(int(total * rate) + 1)
    t0 = 0.0
    for k, (note, dur) in enumerate(tune):
        if note is not None:
            last = k == len(tune) - 1
            ring = dur * (1.0 if last else 1.8)
            t = np.arange(int(ring * rate)) / rate
            env = np.minimum(1.0, t / 0.006) * np.exp(-t * (1.6 if last else 9.0))
            if last:
                env *= np.minimum(1.0, (ring - t) / 0.25)           # the fade out
            notes = note if isinstance(note, tuple) else (note,)
            wav = np.zeros_like(t)
            for n in notes:
                hz = _hz(n) * (1 + (0.004 * np.sin(2 * math.pi * 5.5 * t) if last else 0))
                ph = 2 * math.pi * np.cumsum(hz) / rate
                wav += sum(a * np.sin(h * ph) for h, a in ((1, 1.0), (2, 0.35), (3, 0.18), (4, 0.08)))
            wav *= env / len(notes) ** 0.5
            i = int(t0 * rate)
            seg = out[i:i + len(wav)]
            seg += wav[:len(seg)]
        t0 += dur
    return out * (level / max(1e-9, np.abs(out).max()))


def write_wav(path, samples, rate):
    """Floats in -1..1 as a 16-bit mono WAV."""
    import numpy as np
    pcm = (np.clip(samples, -1, 1) * 32767).astype("<i2")
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm.tobytes())
    return path


def write_chime(path, level=CHIME_LEVEL, rate=CHIME_RATE):
    """The found tune (about 5 s) as a 16-bit mono WAV. Returns the path."""
    return write_wav(path, tune_samples(level=level, rate=rate), rate)


# ---------------- the voice (pi/config/voice.yaml, 2026-11-23) ----------------
EFFECT_KEYS = ("pitch_semitones", "ring_hz", "ring_mix", "metal_ms", "metal_feedback")


def load_voice(name=None, config=None):
    """The voice preset {model: path, effects...} named in voice.yaml (or name)."""
    import yaml
    cfg = yaml.safe_load(Path(config or CONFIG).read_text())
    name = name or cfg["voice"]
    if name not in cfg["voices"]:
        raise ValueError(f"voice {name!r} is not in voice.yaml voices")
    v = dict(cfg["voices"][name])
    unknown = set(v) - {"model", *EFFECT_KEYS}
    if unknown:
        raise ValueError(f"voice {name}: unknown keys {sorted(unknown)}")
    for key, lo, hi in (("pitch_semitones", -6, 6), ("ring_hz", 0, 500), ("ring_mix", 0, 1), ("metal_ms", 0, 30),
                        ("metal_feedback", 0, 0.9)):
        if key in v and not (type(v[key]) in (int, float) and lo <= v[key] <= hi):
            raise ValueError(f"voice {name}: {key} must be between {lo} and {hi}")
    model = Path(v["model"])
    v["model"] = model if model.is_absolute() else MODELS / model
    v["name"] = name
    return v


def length_scale(voice):
    """Piper's length_scale that a pitch shift by resampling brings back to the normal pace."""
    return 2 ** (voice.get("pitch_semitones", 0) / 12)


def apply_effects(path, voice):
    """The voice's effects on a WAV in place (no change when it has none): the pitch (resampled, Piper having spoken
    slower by the same factor), the comb, the ring modulator, then the peak brought back to where it was."""
    import numpy as np
    if not any(voice.get(k) for k in EFFECT_KEYS):
        return path
    with wave.open(str(path), "rb") as w:
        rate, n, width = w.getframerate(), w.getnframes(), w.getsampwidth()
        x = np.frombuffer(w.readframes(n), dtype="<i2").astype(float) / 32768
    if width != 2 or not len(x):
        return path
    peak = np.abs(x).max()
    r = length_scale(voice)
    if r != 1:
        x = np.interp(np.arange(0, len(x) - 1, r), np.arange(len(x)), x)
    if voice.get("metal_ms") and voice.get("metal_feedback"):
        d, fb = max(1, int(rate * voice["metal_ms"] / 1000)), voice["metal_feedback"]
        y = x.copy()
        for i in range(d, len(y), d):                   # y[i] = x[i] + fb * y[i - d], a block at a time
            y[i:i + d] += fb * y[i - d:i - d + len(y[i:i + d])]
        x = y
    if voice.get("ring_hz") and voice.get("ring_mix"):
        m = voice["ring_mix"]
        x = (1 - m) * x + m * x * np.sin(2 * math.pi * voice["ring_hz"] * np.arange(len(x)) / rate)
    x *= peak / max(1e-9, np.abs(x).max())
    return write_wav(path, x, rate)


ASOUND_CARDS = Path("/proc/asound/cards")
SPEAKER_NAME = "UACDemoV10"     # the USB speaker's ALSA card id (Jieli UACDemoV1.0); ROBOT_SPEAKER overrides it
VOLUME_CONTROLS = ("PCM", "Speaker", "Master", "Headphone")
QUIET_START_HOUR = 21          # local Pi time
QUIET_END_HOUR = 8             # local Pi time
QUIET_VOLUME = 15              # maximum playback volume during quiet hours
DEFAULT_VOLUME = 80             # percent; the speaker comes back low (40%) after reboots and replugs


def find_speaker(name=None, cards_file=ASOUND_CARDS):
    """(card id, card number, description) of the USB speaker, found by name, not by number (numbers change when it
    is replugged): the card whose id or description contains name (ROBOT_SPEAKER, else SPEAKER_NAME), else the
    first USB-Audio card. None when there is none (the Pi 5's own outputs are HDMI only)."""
    name = (name or os.environ.get("ROBOT_SPEAKER") or SPEAKER_NAME).lower()
    try:
        text = Path(cards_file).read_text()
    except OSError:
        return None
    cards, lines = [], text.splitlines()
    for i, line in enumerate(lines):
        m = re.match(r"\s*(\d+)\s+\[(\S+)\s*\]:\s*(\S+)\s*-\s*(.*)", line)
        if m:
            desc = lines[i + 1].strip() if i + 1 < len(lines) else m.group(4)
            cards.append((m.group(2), int(m.group(1)), m.group(3), desc))
    for cid, num, drv, desc in cards:
        if name in cid.lower() or name in desc.lower():
            return cid, num, desc
    for cid, num, drv, desc in cards:
        if drv == "USB-Audio":
            return cid, num, desc
    return None


def usb_audio_card():
    """The USB speaker's ALSA card id, or None."""
    sp = find_speaker()
    return sp[0] if sp else None


def set_volume(card, pct, amixer="amixer", cap_only=False):
    """Set the card's playback volume (the first of VOLUME_CONTROLS it has) to pct percent and read it back.
    Returns (control, percent read back). Raises RuntimeError with amixer's words when it fails."""
    pct = max(0, min(100, int(pct)))

    def run(*a):
        r = subprocess.run([amixer, "-c", str(card), *a], capture_output=True, text=True, timeout=5)
        if r.returncode:
            raise RuntimeError((r.stderr or r.stdout).strip()[:200] or f"amixer exit {r.returncode}")
        return r.stdout
    names = re.findall(r"Simple mixer control '([^']+)'", run("scontrols"))
    control = next((c for c in VOLUME_CONTROLS if c in names), names[0] if names else None)
    if control is None:
        raise RuntimeError(f"card {card} has no mixer controls")
    def read():
        got = re.findall(r"\[(\d+)%\]", run("sget", control))
        return max(map(int, got), default=None)

    if cap_only:
        current = read()
        if current is None or current <= pct:
            return control, current
    run("-q", "sset", control, f"{pct}%")
    return control, read()


class PiperProcess:
    """The Piper helper: started once, the model stays loaded. synth() blocks only the speech thread."""

    def __init__(self, python=PIPER_PYTHON, model=MODEL, worker=WORKER, voice=None):
        """voice: a load_voice preset (its model, length_scale and effects), else model as it is."""
        self.voice = voice or {}
        model = self.voice.get("model", model)
        self.p = subprocess.Popen([str(python), str(worker), str(model)], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.n = 0
        self.replies = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()
        first = self.replies.get(timeout=60)    # model load
        if not first.get("ready"):
            raise RuntimeError(f"piper worker did not start: {first}")

    def _read(self):
        for line in self.p.stdout:
            try:
                self.replies.put(json.loads(line))
            except ValueError:
                pass
        self.replies.put({"ok": False, "error": "piper worker exited"})

    def synth(self, text, path):
        self.n += 1
        req = {"id": self.n, "text": text, "path": str(path)}
        if length_scale(self.voice) != 1:
            req["length_scale"] = length_scale(self.voice)
        self.p.stdin.write(json.dumps(req) + "\n")
        self.p.stdin.flush()
        while True:
            r = self.replies.get(timeout=SYNTH_TIMEOUT_S)
            if r.get("id") in (self.n, None):
                if not r.get("ok"):
                    raise RuntimeError(r.get("error"))
                apply_effects(path, self.voice)
                return r.get("ms")

    def close(self):
        try:
            self.p.stdin.close()
            self.p.wait(timeout=3)
        except Exception:                       # noqa: BLE001
            self.p.kill()


class Speaker:
    def __init__(self, run_dir, clock, play="auto", synth=None, volume=None):
        """play: "auto" (play when a USB sound device is present), "wav" (files only), or an ALSA card number or id.
        volume: percent to set the speaker to at start (None leaves it). synth: optional callable(text, path) -> ms,
        in place of the Piper process (tests)."""
        self.dir = Path(run_dir) / "voice"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.clock = clock
        self.log = open(Path(run_dir) / "voice.log", "a", buffering=1)
        self.card = usb_audio_card() if play == "auto" else (None if play == "wav" else str(play))
        self.volume = volume
        self.volume_set = None                  # (control, percent read back), or the error text
        self.speech = queue.Queue()
        self.lock = threading.Lock()
        self.last = {}                          # phrase key -> monotonic time last queued
        self.stopping = threading.Event()        # no more events coming: the events thread drains and ends
        self.speech_done = threading.Event()     # set after the events thread ended: speak what is left, end
        self.events = None
        self.said = self.dropped = 0
        self.piper = None
        self.synth = synth
        self.threads = []

    def write(self, kind, **kw):
        self.log.write(f"{self.clock.ms()} {kind}" + "".join(
            f' {k}="{v}"' if isinstance(v, str) and " " in v else f" {k}={v}" for k, v in kw.items()) + "\n")

    def start(self, events_queue):
        """Start speaking robotd's events. Returns at once: the speech thread loads Piper (about 3 s) and
        robotd's first events wait in the speech queue meanwhile."""
        self.events = events_queue
        if self.card is not None and self.volume is not None:
            try:
                self.volume_set = set_volume(self.card, self.volume)
            except (OSError, RuntimeError, subprocess.SubprocessError) as e:
                self.volume_set = f"failed: {e}"
        vol = self.volume_set
        self.write("voice_on", card=self.card if self.card is not None else "none", queue=SPEECH_QUEUE,
                   volume=(f"{vol[0]}_{vol[1]}%" if isinstance(vol, tuple) else (vol or "unchanged")).replace(" ", "_"))
        for f in (self._events, self._speak):
            t = threading.Thread(target=f, daemon=True, name=f"voice{f.__name__}")
            t.start()
            self.threads.append(t)

    # ---------------- threads ----------------
    def _events(self):
        while not self.stopping.is_set() or not self.events.empty():
            try:
                ev = self.events.get(timeout=0.2)
            except queue.Empty:
                continue
            p = phrase_for(ev)
            if ev.get("event") == "ball_found":
                self.say("", CHIME_KEY, event="ball_found_chime", t_ev=ev.get("t_pi"))
            if p:
                self.say(*p, event=ev.get("event"), t_ev=ev.get("t_pi"))

    def say(self, text, key, urgent=False, event="say", t_ev=None):
        now = time.monotonic()
        with self.lock:
            if now - self.last.get(key, -1e9) < REPEAT_S:
                self.write("drop", event=event, why="repeat", text=text)
                self.dropped += 1
                return
            self.last[key] = now
            if self.speech.qsize() >= SPEECH_QUEUE:
                if not urgent:
                    self.write("drop", event=event, why="queue_full", text=text)
                    self.dropped += 1
                    return
                try:
                    old = self.speech.get_nowait()
                    self.write("drop", event=old[3], why="pushed_out", text=old[0])
                    self.dropped += 1
                except queue.Empty:
                    pass
            self.speech.put((text, key, urgent, event, t_ev, self.clock.ms()))

    def _speak(self):
        if self.synth is None:
            try:
                voice = load_voice()
                self.piper = PiperProcess(voice=voice)
                self.synth = self.piper.synth
                self.write("piper_ready", voice=voice["name"])
            except Exception as e:              # noqa: BLE001 - no venv, no model, worker crashed
                self.write("voice_off", why=str(e)[:120].replace(" ", "_"))
                self.synth = None
        while True:
            try:
                text, key, urgent, event, t_ev, t_q = self.speech.get(timeout=0.2)
            except queue.Empty:
                if self.speech_done.is_set():
                    return
                continue
            if key == CHIME_KEY:
                t = self.clock.ms()
                path = self.dir / f"{t:08d}_{event}.wav"
                try:
                    write_chime(path)
                    ms = 0
                except OSError as e:
                    self.write("error", event=event, text="chime", why=str(e)[:120])
                    continue
            elif self.synth is None:
                self.write("drop", event=event, why="no_piper", text=text)
                self.dropped += 1
                continue
            else:
                t = self.clock.ms()
                path = self.dir / f"{t:08d}_{event}.wav"
                try:
                    ms = self.synth(text, path)
                except Exception as e:              # noqa: BLE001
                    self.write("error", event=event, text=text, why=str(e)[:120])
                    continue
            played = 0
            if self.card is not None:
                try:
                    hour = time.localtime().tm_hour
                    if hour >= QUIET_START_HOUR or hour < QUIET_END_HOUR:
                        _, level = set_volume(self.card, QUIET_VOLUME, cap_only=True)
                        if level is None or level > QUIET_VOLUME:
                            raise RuntimeError("could not confirm quiet-hours volume")
                    dev = f"plughw:{self.card}" if self.card.isdigit() else f"plughw:CARD={self.card}"
                    subprocess.run(["aplay", "-q", "-D", dev, str(path)], timeout=PLAY_TIMEOUT_S)
                    played = 1
                except (OSError, RuntimeError, subprocess.SubprocessError) as e:
                    self.write("play_error", event=event, why=str(e)[:120])
            self.said += 1
            self.write("say", event=event, text=text or key, file=path.name, synth_ms=ms, played=played,
                       wait_ms=t - t_q, since_event_ms=(t - t_ev) if t_ev is not None else "none")

    def close(self, timeout_s=8.0):
        """Turn the remaining events into phrases, say them (up to timeout_s), then stop."""
        self.stopping.set()
        if self.threads:
            self.threads[0].join(timeout=2.0)
            self.speech_done.set()
            self.threads[1].join(timeout=timeout_s)
        if self.piper:
            self.piper.close()
        self.write("voice_off", said=self.said, dropped=self.dropped)
        self.log.close()
