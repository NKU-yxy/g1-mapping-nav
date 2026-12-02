"""Reference receiver for the bridge's velocity stream (docs/interfaces.md, "UDP").

The motion controller is a separate program, not part of this repository. This file is an
independent implementation of the documented wire format. It is what the offline
tests use, and a starting point if you want to drive your own controller:

    nav = NavInput(47321)
    while True:                       # your control loop
        nav.poll()
        cmd = nav.command()
        use(cmd.vx, cmd.wz)           # already zero whenever cmd.ok is False

It only decides which velocity may be used. Balance, the AUTO_NAV switch on the
remote and the emergency stop stay in your controller. Never run on a robot as is.
"""
from collections import Counter, namedtuple
import json
import math
import socket
import time

Command = namedtuple("Command", "ok vx wz reason")

MAX_BYTES = 512
TTL_S = 0.3                   # older than this = the bridge is gone = zero speed
FUTURE_S = 0.05
VX_MAX, WZ_MAX = 0.5, 0.6
VX_MIN, WZ_MIN = 0.25, 0.05   # below these the gait does not respond: treated as zero
KEYS = {"v", "session", "seq", "t", "vx", "wz", "health", "why"}


def envelope(vx, wz):
    """(vx, wz, reason): the allowed velocity. reason is None unless it was refused."""
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return 0.0, 0.0, "not_finite"
    if not 0.0 <= vx <= VX_MAX + 1e-6 or abs(wz) > WZ_MAX + 1e-6:
        return 0.0, 0.0, "out_of_range"
    vx = vx if vx >= VX_MIN else 0.0
    wz = wz if abs(wz) >= WZ_MIN else 0.0
    if vx and wz:
        return 0.0, 0.0, "combined"
    return vx, wz, None


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


class NavInput(object):
    def __init__(self, port, clock=time.monotonic, sock=None):
        self.clock = clock
        if sock is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind(("127.0.0.1", port))
        sock.setblocking(False)
        self.sock = sock
        self.last = None
        self.received = 0
        self.rejected = Counter()

    def poll(self):
        """Read every waiting datagram, keep the newest valid one. Never blocks."""
        while True:
            try:
                data, peer = self.sock.recvfrom(MAX_BYTES + 1)
            except (BlockingIOError, InterruptedError):
                return
            self.received += 1
            problem = self._accept(data, peer)
            if problem:
                self.rejected[problem] += 1

    def _accept(self, data, peer):
        if peer[0] != "127.0.0.1":
            return "peer"
        if len(data) > MAX_BYTES:
            return "too_long"
        try:
            p = json.loads(data.decode("utf-8"))
        except ValueError:
            return "not_json"
        if not isinstance(p, dict) or set(p) != KEYS or p["v"] != 1:
            return "format"
        if (not isinstance(p["session"], str) or type(p["seq"]) is not int or type(p["health"]) is not bool
                or not isinstance(p["why"], str) or not all(_number(p[k]) for k in ("t", "vx", "wz"))):
            return "format"
        age = self.clock() - p["t"]
        if age > TTL_S:
            return "late_stamp"
        if age < -FUTURE_S:
            return "future_stamp"
        if self.last and p["session"] == self.last["session"] and p["seq"] <= self.last["seq"]:
            return "old_seq"
        self.last = p
        return None

    def command(self, now=None):
        now = self.clock() if now is None else now
        p = self.last
        if p is None or now - p["t"] > TTL_S:
            return Command(False, 0.0, 0.0, "nav_stale")
        if not p["health"]:
            return Command(False, 0.0, 0.0, "nav_unhealthy:" + p["why"])
        vx, wz, reason = envelope(p["vx"], p["wz"])
        return Command(reason is None, vx, wz, reason)
