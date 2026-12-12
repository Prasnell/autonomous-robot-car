#!/usr/bin/env python3
"""Voice samples for picking robotd's voice (2026-11-23): the same sentences in each voice in pi/config/voice.yaml,
one WAV per voice, plus the found tune followed by "Found it!" in each. Writes files only, plays nothing:

    python3 pi/tools/voice_samples.py [--out ~/voice_samples] [--voices amy robot_ring ...]

Listen on the laptop: scp -r pi@<pi>:voice_samples . ; then set `voice:` in pi/config/voice.yaml and restart
robotd. Needs Piper's venv (~/venvs/piper) and the models in ~/models/piper.
"""
import argparse
import sys
import tempfile
import wave
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from robot import voice  # noqa: E402

SENTENCES = ("Heading to the island.", "Found it!", "Heading home.")
GAP_S = 0.6


def read(path):
    with wave.open(str(path)) as w:
        return np.frombuffer(w.readframes(w.getnframes()), dtype="<i2").astype(float) / 32768, w.getframerate()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path.home() / "voice_samples")
    ap.add_argument("--voices", nargs="*", help="names from voice.yaml (default: all)")
    args = ap.parse_args()
    names = args.voices or list(yaml.safe_load(voice.CONFIG.read_text())["voices"])
    args.out.mkdir(parents=True, exist_ok=True)
    voice.write_chime(args.out / "found_tune.wav")
    print(args.out / "found_tune.wav")
    for k, name in enumerate(names):
        v = voice.load_voice(name)
        if not v["model"].exists():
            print(f"skip {name}: no model {v['model']}")
            continue
        p = voice.PiperProcess(voice=v)
        try:
            parts, rate = [], None
            with tempfile.TemporaryDirectory() as d:
                for i, text in enumerate(SENTENCES):
                    f = Path(d) / f"{i}.wav"
                    p.synth(text, f)
                    x, rate = read(f)
                    parts += [x, np.zeros(int(GAP_S * rate))]
                found, _ = read(Path(d) / "1.wav")
            out = args.out / f"{k:02d}_{name}.wav"
            voice.write_wav(out, np.concatenate(parts), rate)
            print(out)
            tune = voice.tune_samples(rate=rate)
            voice.write_wav(args.out / f"{k:02d}_{name}_found.wav",
                            np.concatenate([tune, np.zeros(int(0.2 * rate)), found]), rate)
        finally:
            p.close()


if __name__ == "__main__":
    main()
