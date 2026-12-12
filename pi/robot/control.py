"""robotd's control socket (docs/control.md): how the MCP server and the voice adapter reach robotd.

A Unix stream socket in the state folder (~/robot_state/robotd.sock, mode 0600). One JSON object per line each
way: the request {"op": "<name>", "args": {...}} gets one reply, {"ok": true, "result": {...}} or
{"ok": false, "error": "<code>", "detail": "<short text>"}, the same shapes as the MCP tool results
(docs/world-state.md). A connection may send several requests, one after the other. Lines over LINE_MAX bytes
are refused.

Only robotd talks to the ESP32. Nothing here imports Claude or the MCP SDK.
"""

import json
import os
import socket
import socketserver
import threading
from pathlib import Path

LINE_MAX = 65536
SOCKET_NAME = "robotd.sock"
# never sent twice: robotd may have acted on the first one before the link broke (a stale stick update must not
# move the car either: the page sends a fresh one anyway)
NO_RETRY = {"drive", "turn", "arc", "go_to_tag", "go_to_landmark", "find_ball", "go_home", "follow_path", "teleop_start",
            "teleop_stick"}


class ToolError(Exception):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code, self.detail = code, detail


def err(code, detail):
    return {"ok": False, "error": code, "detail": detail}


class _Handler(socketserver.StreamRequestHandler):
    def setup(self):
        super().setup()
        with self.server.conn_lock:
            self.server.conns.add(self.request)

    def finish(self):
        with self.server.conn_lock:
            self.server.conns.discard(self.request)
        try:
            super().finish()
        except OSError:
            pass

    def handle(self):
        while not self.server.closing:
            line = self.rfile.readline(LINE_MAX + 1)
            if not line:
                return
            if len(line) > LINE_MAX:
                self._send(err("bad_args", f"request longer than {LINE_MAX} bytes"))
                return
            try:
                req = json.loads(line)
                if not isinstance(req, dict) or not isinstance(req.get("op"), str):
                    raise ValueError("need {\"op\": name, \"args\": {...}}")
                args = req.get("args") or {}
                if not isinstance(args, dict):
                    raise ValueError("args must be an object")
            except ValueError as e:
                self._send(err("bad_args", f"not a valid request: {e}"))
                continue
            if self.server.closing:
                self._send(err("robotd_down", "robotd is shutting down"))
                return
            self._send(self.server.dispatch(req["op"], args))

    def _send(self, obj):
        try:
            self.wfile.write((json.dumps(obj) + "\n").encode())
        except OSError:
            pass


class _Server(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    allow_reuse_address = True


class ControlServer:
    """Serves dispatch(op, args) -> reply dict on a Unix socket, on its own threads."""

    def __init__(self, path, dispatch):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            if _alive(self.path):
                raise RuntimeError(f"another robotd is serving {self.path}")
            self.path.unlink()
        old = os.umask(0o177)
        try:
            self.srv = _Server(str(self.path), _Handler)
        finally:
            os.umask(old)
        self.srv.dispatch = dispatch
        self.srv.closing = False
        self.srv.conns = set()
        self.srv.conn_lock = threading.Lock()
        self.thread = threading.Thread(target=self.srv.serve_forever, kwargs={"poll_interval": 0.2}, daemon=True,
                                       name="control")
        self.thread.start()

    def close(self):
        """Stop accepting, and end open connections too, so no request runs after robotd closes the port."""
        self.srv.closing = True
        self.srv.shutdown()
        self.srv.server_close()
        with self.srv.conn_lock:
            conns = list(self.srv.conns)
        for c in conns:
            try:
                c.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        try:
            self.path.unlink()
        except FileNotFoundError:
            pass


def _alive(path):
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(0.5)
    try:
        s.connect(str(path))
        return True
    except OSError:
        return False
    finally:
        s.close()


class Client:
    """A connection to robotd. call() returns robotd's reply dict; when robotd cannot be reached the reply is
    {"ok": false, "error": "robotd_down", ...} rather than an exception."""

    def __init__(self, path, timeout_s=30.0):
        self.path, self.timeout_s = Path(path), timeout_s
        self.sock = self.rf = None
        self.lock = threading.Lock()

    def _connect(self):
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(self.timeout_s)
        s.connect(str(self.path))
        self.sock, self.rf = s, s.makefile("rb")

    def close(self):
        if self.sock:
            try:
                self.rf.close()
                self.sock.close()
            except OSError:
                pass
        self.sock = self.rf = None

    def call(self, op, timeout_s=None, **args):
        with self.lock:
            for attempt in (0, 1) if op not in NO_RETRY else (1,):   # one reconnect: robotd may have restarted
                try:
                    if self.sock is None:
                        self._connect()
                    self.sock.settimeout(timeout_s or self.timeout_s)
                    self.sock.sendall((json.dumps({"op": op, "args": args}) + "\n").encode())
                    line = self.rf.readline(LINE_MAX + 1)
                    if not line:
                        raise ConnectionError("robotd closed the connection")
                    return json.loads(line)
                except socket.timeout:
                    self.close()
                    return err("robotd_timeout", f"no reply from robotd to {op} within {timeout_s or self.timeout_s} s")
                except (OSError, ConnectionError, ValueError) as e:
                    self.close()
                    if attempt:
                        return err("robotd_down", f"cannot reach robotd at {self.path}: {e}")
        return err("robotd_down", "unreachable")
