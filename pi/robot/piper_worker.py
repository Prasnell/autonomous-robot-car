"""Piper text-to-speech as a long-running helper process (stage 09 voice). Runs in Piper's own venv:

    ~/venvs/piper/bin/python pi/robot/piper_worker.py <model.onnx>

The model loads once. Each request is one JSON line on stdin, {"id": n, "text": "...", "path": "out.wav"} (and
optionally "length_scale": slower above 1, for robot/voice.py's pitch shift); the
reply is one JSON line on stdout, {"id": n, "ok": true, "ms": synth time} or {"id": n, "ok": false, "error": "..."}.
The first line out is {"ready": true} once the model is loaded. robot/voice.py talks to it; nothing here is
imported by the robot stack.
"""

import json
import sys
import time
import wave


def main():
    from piper import PiperVoice, SynthesisConfig
    voice = PiperVoice.load(sys.argv[1])
    print(json.dumps({"ready": True}), flush=True)
    for line in sys.stdin:
        try:
            req = json.loads(line)
        except ValueError:
            continue
        t0 = time.monotonic()
        try:
            syn = SynthesisConfig(length_scale=float(req["length_scale"])) if req.get("length_scale") else None
            with wave.open(req["path"], "wb") as w:
                voice.synthesize_wav(req["text"], w, syn_config=syn)
            out = {"id": req.get("id"), "ok": True, "ms": round((time.monotonic() - t0) * 1000)}
        except Exception as e:                  # noqa: BLE001 - report any failure to the caller
            out = {"id": req.get("id"), "ok": False, "error": str(e)[:200]}
        print(json.dumps(out), flush=True)


if __name__ == "__main__":
    main()
