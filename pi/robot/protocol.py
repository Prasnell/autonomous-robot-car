"""Serial protocol v1 constants and the parser for ESP32 lines (docs/protocol.md)."""

import re

PROTO = 1
BAUD = 115200
DEFAULT_PORT = "/dev/ttyAMA0"   # Pi 5 header UART (pins 8 and 10), dtparam=uart0=on, confirmed 2026-10-21
HB_MS = 100                     # heartbeat period; the ESP32 trips after 500 ms of silence
LINE_MAX_CHARS = 400
SEQ_MAX = 65535                 # sequence IDs run 1 to 65535 and wrap; 0 is the ESP32's own messages


DECIMAL = re.compile(r"-?\d+\.\d+")


def kv(tokens):
    """{key: value} from key=value tokens. Integers become ints, decimals (fw 2.2.0: he=12.3) floats; anything
    else (fw=2.2.0-imu, i2c=0x33,0x6A) stays a string."""
    out = {}
    for t in tokens:
        if "=" in t:
            k, v = t.split("=", 1)
            try:
                out[k] = int(v)
            except ValueError:
                out[k] = float(v) if DECIMAL.fullmatch(v) else v
    return out


def parse_rx(line):
    """Parse one ESP32 line. Returns a dict with 'type', or None if the line is not a known message."""
    tok = line.split()
    if not tok:
        return None
    head = tok[0]
    try:
        if head in ("ACK", "REJ") and len(tok) >= 2:
            if head == "ACK" and len(tok) != 2:
                return None
            if head == "REJ" and len(tok) != 3:
                return None
            return {"type": head, "seq": int(tok[1]), "reason": tok[2] if head == "REJ" else None}
        if head == "EVT" and len(tok) >= 4:
            d = kv(tok[3:])
            if "ms" not in d:
                return None
            return {"type": "EVT", "seq": int(tok[1]), "kind": tok[2], **d}
        if head in ("ST", "TOF", "HELLO"):
            d = kv(tok[1:])
            need = {"ST": ("ms", "mode", "cmd"), "TOF": ("ms", "l", "c", "r"), "HELLO": ("proto", "fw", "mode")}[head]
            if not all(k in d for k in need):
                return None
            return {"type": head, **d}
        if head == "GRID" and len(tok) == 3:
            vals = tok[2].split(",")
            if len(vals) != 64:
                return None
            return {"type": "GRID", **kv(tok[1:2]), "grid": [int(v) for v in vals]}
    except ValueError:
        return None
    return None
