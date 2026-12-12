"""The Pi side of the serial link to the ESP32 (docs/protocol.md, docs/logging.md).

One Bridge owns the port. It sends HB every 100 ms from its own thread (never from a model),
numbers every command, matches ACK / REJ / EVT / ST / GRID replies to the command that asked,
keeps the latest TOF, ST and HELLO (passing their wheels= to robot/wheels.py, fw 2.3.0), and writes every line, both directions, to bridge.log as
`<t_pi> TX|RX <line>`, plus `<t_pi> NOTE <key=value ...>` markers from the caller.

Rules from the protocol it relies on:
  - every command gets exactly one ACK or REJ, then at most one EVT with the same sequence ID
  - a reply whose sequence ID matches nothing in flight is counted as an orphan and otherwise ignored
  - the first line after the Pi boots can be lost to noise on the ESP32 RX, so open() sends a bare newline
"""

import threading
import time
from collections import deque

import serial

from . import wheels
from .protocol import BAUD, HB_MS, PROTO, SEQ_MAX, parse_rx

RX_KEEP = 20000                 # RX lines kept in memory for wait_for(); older ones are dropped
DONE_KEEP = 4000                # finished commands kept for lookups by sequence ID


class BridgeError(Exception):
    pass


class Command:
    """One numbered command and everything the ESP32 sent back for it."""

    def __init__(self, seq, body, t):
        self.seq, self.body, self.t = seq, body, t
        tok = body.split()
        self.verb = tok[0].upper() if tok else ""
        self.args = tok[1:]
        self.reply = self.reply_t = None      # parsed ACK or REJ, t_pi
        self.evt = self.evt_t = None          # parsed EVT, t_pi
        self.st = None                        # ST line answering a STATUS
        self.grid = None                      # GRID line answering a GRID

    @property
    def acked(self):
        return self.reply is not None and self.reply["type"] == "ACK"

    @property
    def wants_evt(self):
        """Motion commands end with an EVT. In robot_v21 today that is VEL only."""
        return self.verb in ("VEL", "DRIVE", "TURN", "ARC", "UNTIL")

    @property
    def finished(self):
        """Has everything it will get: the reply, and the EVT / ST / GRID line it is due."""
        if self.reply is None:
            return False
        if not self.acked:
            return True
        if self.wants_evt:
            return self.evt is not None
        if self.verb == "STATUS":
            return self.st is not None
        if self.verb == "GRID":
            return self.grid is not None
        return True


class Bridge:
    """Serial owner. Thread safe: send() and wait_*() may be called from any thread."""

    def __init__(self, port, log_path, clock, baud=BAUD, hb_ms=HB_MS, ack_max_ms=50, on_line=None):
        self.ser = serial.Serial(port, baud, timeout=0.05, exclusive=True)
        self.port = port
        self.clock = clock
        self.hb_ms = hb_ms
        self.ack_max_ms = ack_max_ms
        self.on_line = on_line                  # optional callback(t, line, parsed) on every RX line
        self.log = open(log_path, "a", buffering=1)
        self.lock = threading.Lock()            # serial writes, log lines, command table, stats
        self.cond = threading.Condition()       # new RX lines
        self.rx = []                            # (t_pi, line, parsed or None)
        self.rx_base = 0                        # absolute index of rx[0]
        self.seq = 0
        self.beat = "hb"                        # "hb": HB every hb_ms; None: paused, the caller feeds the watchdog
        self.pending = {}                       # seq -> Command, until ACK or REJ
        self.cmds = {}                          # seq -> Command, most recent use of each seq
        self.awaiting_evt = {}                  # seq -> Command, ACKed motion command without its EVT yet
        self.awaiting_st = deque()              # ACKed STATUS commands waiting for their ST line
        self.awaiting_grid = deque()
        self.done = deque()
        self.last_tof = self.last_st = self.hello = None    # (t_pi, parsed)
        self.last_rx_t = None                   # t_pi of the newest RX line of any kind (robotd's esp32_silent watch)
        self.watchdog_trips = []                # (t_pi, parsed EVT 0 WATCHDOG)
        self.stats = dict(sent=0, answered=0, late=0, rej=0, garbled=0, orphans=0, tof=0, evt=0, max_ack=0,
                          tier0=0, hb=0, hb_gap=0)     # hb_gap: longest time between two HB lines, ms
        self.last_hb = None
        self.error = None                       # set if the serial port fails; the threads then stop
        self.running = True
        self.ser.reset_input_buffer()
        self.ser.write(b"\n")                   # ends any noise the ESP32 picked up while the Pi booted
        self.threads = [threading.Thread(target=f, daemon=True, name=f.__name__)
                        for f in (self._reader, self._heartbeat)]
        for th in self.threads:
            th.start()

    # ---------------- writing ----------------
    def _write(self, lines):
        with self.lock:
            return self._write_locked(lines)

    def _write_locked(self, lines):
        if self.error:
            raise BridgeError(f"serial port failed: {self.error}")
        self.ser.write("".join(l + "\n" for l in lines).encode("ascii"))
        t = self.clock.ms()
        made = []
        for l in lines:
            self.log.write(f"{t} TX {l}\n")
            head, _, body = l.partition(" ")
            if head.isdigit():
                c = Command(int(head), body, t)
                self.pending[c.seq] = c
                self.cmds[c.seq] = c
                self.stats["sent"] += 1
                made.append(c)
            else:
                self.stats["hb"] += 1
                if self.last_hb is not None:
                    self.stats["hb_gap"] = max(self.stats["hb_gap"], t - self.last_hb)
                self.last_hb = t
        return made

    def next_seq(self):
        self.seq = self.seq % SEQ_MAX + 1
        return self.seq

    def send(self, *bodies):
        """Send `<seq> <body>` lines in one write, without waiting. Returns the Command (or a list)."""
        with self.lock:                         # numbering and writing in one step keeps IDs in wire order
            made = self._write_locked([f"{self.next_seq()} {b}" for b in bodies])
        return made if len(made) > 1 else made[0]

    def cmd(self, *bodies):
        """Like send(), but returns the sequence IDs."""
        made = self.send(*bodies)
        return [c.seq for c in made] if isinstance(made, list) else made.seq

    def note(self, **kw):
        with self.lock:
            self.log.write(f"{self.clock.ms()} NOTE " + " ".join(f"{k}={v}" for k, v in kw.items()) + "\n")

    def pause_heartbeat(self):
        self.beat = None

    def resume_heartbeat(self):
        self.last_hb = None                     # a deliberate pause is not a gap
        self.beat = "hb"

    # ---------------- threads ----------------
    def _heartbeat(self):
        nxt = time.monotonic()
        while self.running and not self.error:
            if self.beat == "hb":
                try:
                    self._write(["HB"])
                except (OSError, serial.SerialException, BridgeError) as e:
                    self._fail(e)
            nxt += self.hb_ms / 1000
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _reader(self):
        buf = b""
        while self.running and not self.error:
            try:
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except (OSError, serial.SerialException, TypeError) as e:
                if self.running:
                    self._fail(e)
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._got(raw.decode("ascii", errors="replace").rstrip("\r"))

    def _fail(self, e):
        with self.lock:
            if self.error is None:
                self.error = str(e) or type(e).__name__
                self.log.write(f"{self.clock.ms()} NOTE event=serial_error detail={self.error.replace(' ', '_')}\n")
        with self.cond:
            self.cond.notify_all()

    def _finish(self, c):
        self.done.append(c)
        while len(self.done) > DONE_KEEP:
            old = self.done.popleft()
            if self.cmds.get(old.seq) is old:
                del self.cmds[old.seq]

    def _got(self, line):
        m = parse_rx(line)
        with self.lock:
            t = self.clock.ms()
            self.log.write(f"{t} RX {line}\n")
            self.last_rx_t = t
            s = self.stats
            if m is None:
                s["garbled"] += 1
            elif m["type"] in ("ACK", "REJ"):
                c = self.pending.pop(m["seq"], None)
                if c is None:
                    s["orphans"] += 1
                else:
                    c.reply, c.reply_t = m, t
                    s["answered"] += 1
                    lat = t - c.t
                    s["max_ack"] = max(s["max_ack"], lat)
                    if lat > self.ack_max_ms:
                        s["late"] += 1
                    if m["type"] == "REJ":
                        s["rej"] += 1
                    elif c.wants_evt:
                        self.awaiting_evt[c.seq] = c
                    elif c.verb == "STATUS":
                        self.awaiting_st.append(c)
                    elif c.verb == "GRID":
                        self.awaiting_grid.append(c)
                    if c.finished:
                        self._finish(c)
            elif m["type"] == "EVT":
                s["evt"] += 1
                if m["seq"] == 0:
                    if m["kind"] == "WATCHDOG":
                        self.watchdog_trips.append((t, m))
                else:
                    c = self.awaiting_evt.pop(m["seq"], None)
                    if c is None:
                        s["orphans"] += 1
                    else:
                        c.evt, c.evt_t = m, t
                        self._finish(c)
                    if m["kind"] == "TIER0":
                        s["tier0"] += 1
            elif m["type"] == "ST":
                self.last_st = (t, m)
                wheels.note(m)
                if self.awaiting_st:
                    c = self.awaiting_st.popleft()
                    c.st = m
                    self._finish(c)
                else:
                    s["orphans"] += 1
            elif m["type"] == "GRID":
                if self.awaiting_grid:
                    c = self.awaiting_grid.popleft()
                    c.grid = m
                    self._finish(c)
                else:
                    s["orphans"] += 1
            elif m["type"] == "TOF":
                s["tof"] += 1
                self.last_tof = (t, m)
            elif m["type"] == "HELLO":
                self.hello = (t, m)
                wheels.note(m)
        if self.on_line:
            self.on_line(t, line, m)
        with self.cond:
            self.rx.append((t, line, m))
            if len(self.rx) > RX_KEEP:
                drop = len(self.rx) - RX_KEEP // 2
                del self.rx[:drop]
                self.rx_base += drop
            self.cond.notify_all()

    # ---------------- waiting ----------------
    def mark(self):
        """A position in the RX stream, for wait_for(since=...)."""
        with self.cond:
            return self.rx_base + len(self.rx)

    def wait_for(self, pred, timeout_s, since=0):
        """First RX entry (t, line, parsed) from position `since` on with pred(parsed) true, or None."""
        end = time.monotonic() + timeout_s
        i = since
        with self.cond:
            while True:
                i = max(i, self.rx_base)
                while i - self.rx_base < len(self.rx):
                    e = self.rx[i - self.rx_base]
                    i += 1
                    if e[2] is not None and pred(e[2]):
                        return e
                left = end - time.monotonic()
                if left <= 0 or self.error:
                    return None
                self.cond.wait(left)

    def wait_until(self, cond_fn, timeout_s):
        """Wait until cond_fn() is true (checked on every RX line). Returns its last value."""
        end = time.monotonic() + timeout_s
        with self.cond:
            while True:
                v = cond_fn()
                left = end - time.monotonic()
                if v or left <= 0 or self.error:
                    return v
                self.cond.wait(left)

    def wait_reply(self, c, timeout_s=0.5):
        """Wait for the ACK or REJ of a Command. Returns the parsed reply or None."""
        return self.wait_until(lambda: c.reply, timeout_s)

    def wait_evt(self, c, timeout_s):
        return self.wait_until(lambda: c.evt, timeout_s)

    def wait_done(self, c, timeout_s):
        """Wait until a Command has everything it will get (reply, and EVT / ST / GRID when due)."""
        return self.wait_until(lambda: c.finished, timeout_s)

    def entries_since(self, mark):
        with self.cond:
            return list(self.rx[max(0, mark - self.rx_base):])

    def lines_for(self, seqs, since):
        """RX lines since position `since` that carry one of these sequence IDs."""
        return [l for _, l, m in self.entries_since(since) if m and m.get("seq") in seqs]

    def waiting_since_rx_ms(self):
        """Age of the oldest command sent after the newest RX line and still without its ACK or REJ, ms (0 if none):
        how long the ESP32 has had a question and said nothing at all. Older unanswered commands (lost lines) do not
        count: the ESP32 has spoken since."""
        now = self.clock.ms()
        with self.lock:
            last = self.last_rx_t if self.last_rx_t is not None else -1
            return max((now - c.t for c in self.pending.values() if c.t >= last), default=0)

    def unanswered(self, older_than_ms=500):
        now = self.clock.ms()
        with self.lock:
            return sum(1 for c in self.pending.values() if now - c.t > older_than_ms)

    # ---------------- modes ----------------
    def go_remote(self, timeout_s=1.0, tries=3, boot_s=4.0):
        """MODE REMOTE, then wait for HELLO mode=REMOTE. Refuses an ESP32 with another protocol version.

        An ESP32 that is booting (just flashed, reset, powered up) loses the line and later sends its boot HELLO
        (mode=IDLE); one that resets after the ACK sends that HELLO instead of mode=REMOTE. Either way it waits up to
        boot_s for the boot HELLO, logs NOTE event=go_remote_retry, and sends MODE REMOTE again, up to tries times
        in all (session 20261030-090000-s04 failed that way)."""
        why = "no reply"
        for k in range(tries):
            mark = self.mark()
            c = self.send("MODE REMOTE")
            acked = self.wait_reply(c, timeout_s) and c.acked
            hello = self.wait_for(lambda m: m["type"] == "HELLO" and (not acked or m["mode"] == "REMOTE"),
                                  timeout_s if acked else boot_s, mark)
            if hello and hello[2]["proto"] != PROTO:
                raise BridgeError(f"ESP32 speaks protocol {hello[2]['proto']}, this bridge knows {PROTO}. "
                                  "Not driving it")
            if acked and hello:
                return hello
            boot = self.wait_for(lambda m: m["type"] == "HELLO" and m["mode"] != "REMOTE", 0, mark)
            why = ("boot HELLO mode=IDLE" if boot else "ACK but no HELLO mode=REMOTE" if acked else
                   c.reply["type"] + (" " + str(c.reply.get("reason")) if c.reply.get("reason") else "")
                   if c.reply else "no reply")
            if k + 1 < tries:
                self.note(event="go_remote_retry", attempt=k + 1, why=why.replace(" ", "_"))
                time.sleep(0.2)
        raise BridgeError(f"MODE REMOTE failed {tries} times (last: {why}). Check the wires (Pi 8 to GPIO 16, Pi 10 "
                          "to GPIO 17, GND) and that the ESP32 is running robot_v21")

    def close(self, stop=True):
        """Optionally STOP and MODE IDLE first, then stop the threads and close the port and the log."""
        if stop and not self.error:
            try:
                self.send("STOP", "MODE IDLE")
                time.sleep(0.3)
            except (OSError, serial.SerialException, BridgeError):
                pass
        self.running = False
        for th in self.threads:
            th.join(timeout=1)
        try:
            self.ser.close()
        finally:
            self.log.close()
