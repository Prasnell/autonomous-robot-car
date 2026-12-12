"""The Pi's own health for robotd's logs: CPU temperature, throttling and under-voltage flags, the 5 V input, and the
kernel's USB and camera lines. Run 20261119-090000-demo had 24 camera stalls, nearly all within 150 ms of a motor
start, and the boot's kernel log was gone by the time anyone looked (the journal is not kept across reboots), so
robotd now writes these into the run folder as they happen.

A poller thread reads vcgencmd every POLL_S (each call takes 10 to 30 ms, kept off robotd's main loop);
kernel_lines() reads the kernel log since a monotonic time, for a camera stall."""

import re
import subprocess
import threading
import time

POLL_S = 5.0                    # robotd reads the temperature, throttle flags and 5 V input this often (health line, pi_power on a change)
KERNEL_RE = re.compile(r"usb|uvc|video|voltage|throttl|xhci|hub", re.I)
# vcgencmd get_throttled bits: 0 under-voltage now, 1 ARM frequency capped now, 2 throttled now, 3 soft temperature
# limit now; 16 to 19 the same since boot
_THROTTLE_BITS = {0: "undervoltage", 1: "freq_capped", 2: "throttled", 3: "soft_temp_limit",
                 16: "undervoltage_since_boot", 17: "freq_capped_since_boot", 18: "throttled_since_boot",
                 19: "soft_temp_limit_since_boot"}


def _run(args, timeout=2.0):
    try:
        return subprocess.run(args, capture_output=True, text=True, timeout=timeout).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def read_once():
    """{temp_c, throttled (hex text), throttle_flags (list), ext5v_v} with None for what could not be read."""
    out = {"temp_c": None, "throttled": None, "throttle_flags": [], "ext5v_v": None}
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            out["temp_c"] = round(int(f.read().strip()) / 1000, 1)
    except (OSError, ValueError):
        pass
    m = re.search(r"throttled=(0x[0-9a-fA-F]+)", _run(["vcgencmd", "get_throttled"]))
    if m:
        bits = int(m.group(1), 16)
        out["throttled"] = m.group(1)
        out["throttle_flags"] = [name for b, name in _THROTTLE_BITS.items() if bits >> b & 1]
    m = re.search(r"EXT5V_V volt\(\d+\)=([0-9.]+)V", _run(["vcgencmd", "pmic_read_adc", "EXT5V_V"]))
    if m:
        out["ext5v_v"] = round(float(m.group(1)), 3)
    return out


def kernel_lines(since_s=10.0, limit=8):
    """The kernel log's USB, camera and power lines from the last since_s seconds (newest last), or []."""
    text = _run(["journalctl", "-k", "--no-pager", "-o", "short-monotonic", "--since", f"-{int(since_s)}s"])
    if not text:
        text = _run(["dmesg"])
        if text:
            now = time.clock_gettime(time.CLOCK_MONOTONIC)
            keep = []
            for line in text.splitlines():
                m = re.match(r"\[\s*([0-9.]+)\]", line)
                if m and now - float(m.group(1)) <= since_s:
                    keep.append(line)
            text = "\n".join(keep)
    lines = [ln for ln in text.splitlines() if KERNEL_RE.search(ln)]
    return lines[-limit:]


class Poller:
    """Polls read_once() every POLL_S on a daemon thread. latest: the last reading. on_change(old, new) is called when
    the throttle flags change (an under-voltage that comes and goes between two health lines is still caught by the
    since-boot bits)."""

    def __init__(self, on_change=None, poll_s=POLL_S, reader=read_once):
        self.latest = {}
        self.on_change = on_change
        self.poll_s = poll_s
        self.reader = reader
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._loop, daemon=True, name="pihealth")
        self.thread.start()

    def _loop(self):
        while not self.stop.is_set():
            new = self.reader()
            old, self.latest = self.latest, new
            if self.on_change and old and old.get("throttle_flags") != new.get("throttle_flags"):
                try:
                    self.on_change(old, new)
                except Exception:       # noqa: BLE001 - a logging failure never stops the poller
                    pass
            self.stop.wait(self.poll_s)

    def fields(self):
        """For robotd's health line: pi_temp_c, pi_throttled, pi_5v (absent when unknown)."""
        h = self.latest
        out = {}
        if h.get("temp_c") is not None:
            out["pi_temp_c"] = h["temp_c"]
        if h.get("throttled") is not None:
            out["pi_throttled"] = h["throttled"]
        if h.get("ext5v_v") is not None:
            out["pi_5v"] = h["ext5v_v"]
        return out

    def close(self):
        self.stop.set()
