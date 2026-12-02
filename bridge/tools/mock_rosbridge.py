#!/usr/bin/env python3
"""OFFLINE DEMO of the goal page: a fake rosbridge around a simulated bridge. No ROS, no robot.

    python3 mock_rosbridge.py [--map site.yaml] [--start X,Y,YAW_DEG] [--person-s 8] [--http 8000] [--ws 9090]
    then open http://localhost:8000/

Serves bridge/web/index.html and a map (a generated 10 x 6 m demo map unless
--map is given) and speaks just enough of the rosbridge v2 JSON protocol:
subscribe /hiking_nav/state and /hiking_nav/plan, publish /hiking_nav/goal and
/hiking_nav/cancel, refuse anything else like the hiking_web.launch whitelist.

Behind it runs tools/nav_sim.py: the REAL Navigator / PathFollower / Clearance
of the bridge, with an A* planner on the map, ray-cast "lidar", a lagged
Hiking stand-in and a person who stands on each route (>= 3 m) for
--person-s seconds (0 = no person). See nav_sim.py for what is stand-in.
Python stdlib only.
"""
import argparse
import base64
import functools
import hashlib
import http.server
import json
import math
import os
import shutil
import socket
import struct
import tempfile
import threading
import time

from nav_sim import Grid, SimBridge

GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
WHITELIST = {"/hiking_nav/state", "/hiking_nav/plan", "/hiking_nav/goal", "/hiking_nav/cancel"}
HERE = os.path.dirname(os.path.abspath(__file__))
WEB = os.path.join(os.path.dirname(HERE), "web", "index.html")


# ------------------------------------------------------------------ demo map
def write_demo_map(directory):
    """10 x 6 m room, 0.05 m/px: walls, two rack rows, a painted no-go strip, an unknown corner."""
    res, w, h = 0.05, 200, 120
    px = bytearray([254]) * (w * h)                 # free

    def rect(x0, y0, x1, y1, value):               # metres in the map frame, origin (-1, -2)
        for row in range(h):
            y = -2.0 + (h - 1 - row + 0.5) * res
            if not y0 <= y <= y1:
                continue
            for col in range(w):
                x = -1.0 + (col + 0.5) * res
                if x0 <= x <= x1:
                    px[row * w + col] = value
    rect(-1.0, -2.0, 9.0, -1.9, 0); rect(-1.0, 3.9, 9.0, 4.0, 0)          # walls
    rect(-1.0, -2.0, -0.9, 4.0, 0); rect(8.9, -2.0, 9.0, 4.0, 0)
    rect(1.0, 0.6, 6.0, 1.2, 0); rect(1.0, 2.4, 6.0, 3.0, 0)             # rack rows
    rect(7.2, 2.2, 8.9, 3.9, 205)                                        # unknown corner
    rect(6.6, -1.9, 7.0, -0.6, 0)                                        # painted step (no-go)
    with open(os.path.join(directory, "demo_site.pgm"), "wb") as fh:
        fh.write(b"P5\n# demo map from mock_rosbridge.py\n%d %d\n255\n" % (w, h) + bytes(px))
    with open(os.path.join(directory, "map.yaml"), "w") as fh:
        fh.write("image: demo_site.pgm\nresolution: 0.05\norigin: [-1.0, -2.0, 0.0]\n"
                 "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")


# ------------------------------------------------------------------ simulated bridge
class SimAdapter(object):
    """nav_sim.SimBridge behind the topics the page uses."""

    def __init__(self, sim):
        self.sim = sim

    def set_goal(self, x, y, yaw):
        refused = self.sim.set_goal(x, y, yaw)
        if refused:
            print("goal refused: " + refused, flush=True)

    def cancel(self):
        self.sim.cancel()

    def state(self):
        return self.sim.state()

    def plan_msg(self):
        return {"header": {"frame_id": "map"},
                "poses": [{"pose": {"position": {"x": x, "y": y, "z": 0.0}}} for x, y in self.sim.plan_points()]}


# ------------------------------------------------------------------ minimal WebSocket
def ws_handshake(conn):
    data = b""
    while b"\r\n\r\n" not in data:
        chunk = conn.recv(4096)
        if not chunk:
            return False
        data += chunk
    key = None
    for line in data.decode("latin-1").split("\r\n"):
        if line.lower().startswith("sec-websocket-key:"):
            key = line.split(":", 1)[1].strip()
    if not key:
        return False
    accept = base64.b64encode(hashlib.sha1((key + GUID).encode()).digest()).decode()
    conn.sendall(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                  "Sec-WebSocket-Accept: %s\r\n\r\n" % accept).encode())
    return True


def ws_recv(conn):
    def exact(n):
        buf = b""
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                raise ConnectionError
            buf += chunk
        return buf
    b1, b2 = exact(2)
    opcode, masked, length = b1 & 0x0F, b2 & 0x80, b2 & 0x7F
    if length == 126:
        length = struct.unpack(">H", exact(2))[0]
    elif length == 127:
        length = struct.unpack(">Q", exact(8))[0]
    mask = exact(4) if masked else b"\0\0\0\0"
    payload = bytes(c ^ mask[i % 4] for i, c in enumerate(exact(length)))
    return opcode, payload


def ws_send(conn, text, lock):
    data = text.encode()
    head = bytes([0x81])
    if len(data) < 126:
        head += bytes([len(data)])
    elif len(data) < 65536:
        head += bytes([126]) + struct.pack(">H", len(data))
    else:
        head += bytes([127]) + struct.pack(">Q", len(data))
    with lock:
        conn.sendall(head + data)


class Client(threading.Thread):
    def __init__(self, conn, robot, log_path):
        threading.Thread.__init__(self, daemon=True)
        self.conn, self.robot, self.log_path = conn, robot, log_path
        self.lock = threading.Lock()
        self.subs = {}      # topic -> throttle seconds
        self.alive = True

    def send(self, obj):
        try:
            ws_send(self.conn, json.dumps(obj), self.lock)
        except OSError:
            self.alive = False

    def record(self, obj):
        if self.log_path:
            with open(self.log_path, "a") as fh:
                fh.write(json.dumps(dict(obj, t=time.time())) + "\n")

    def run(self):
        try:
            if not ws_handshake(self.conn):
                return
            threading.Thread(target=self.pump, daemon=True).start()
            while self.alive:
                opcode, payload = ws_recv(self.conn)
                if opcode == 8:
                    break
                if opcode != 1:
                    continue
                self.handle(json.loads(payload.decode()))
        except (ConnectionError, OSError, ValueError):
            pass
        finally:
            self.alive = False
            self.conn.close()

    def refuse(self, topic):
        self.send({"op": "status", "level": "warning",
                   "msg": "No match found for topic, cancelling subscription to: " + topic})

    def handle(self, m):
        op, topic = m.get("op"), m.get("topic")
        self.record(m)
        if op in ("subscribe", "advertise", "publish") and topic not in WHITELIST:
            return self.refuse(topic)
        if op == "subscribe":
            self.subs[topic] = max(0.05, m.get("throttle_rate", 0) / 1000.0)
        elif op == "unsubscribe":
            self.subs.pop(topic, None)
        elif op == "publish" and topic == "/hiking_nav/goal":
            p, q = m["msg"]["pose"]["position"], m["msg"]["pose"]["orientation"]
            has_yaw = abs(q["x"]) + abs(q["y"]) + abs(q["z"]) + abs(q["w"]) > 1e-6
            yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
            self.robot.set_goal(float(p["x"]), float(p["y"]), yaw if has_yaw else None)
        elif op == "publish" and topic == "/hiking_nav/cancel":
            self.robot.cancel()

    def pump(self):
        last = {}
        while self.alive:
            now = time.monotonic()
            for topic, every in list(self.subs.items()):
                if now - last.get(topic, 0.0) < every:
                    continue
                last[topic] = now
                if topic == "/hiking_nav/state":
                    msg = {"data": json.dumps(self.robot.state())}
                elif topic == "/hiking_nav/plan":
                    msg = self.robot.plan_msg()
                else:
                    continue
                self.send({"op": "publish", "topic": topic, "msg": msg})
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--http", type=int, default=8000)
    ap.add_argument("--ws", type=int, default=9090)
    ap.add_argument("--map", help="a map_server yaml (with a .pgm image) instead of the demo map")
    ap.add_argument("--log", help="append every message from the page to this JSONL file")
    ap.add_argument("--start", help="robot start X,Y,YAW_DEG in the map frame (default: first open spot)")
    ap.add_argument("--person-s", type=float, default=8.0,
                    help="how long the simulated person stands on each route, s (0 = never)")
    args = ap.parse_args()

    serve = tempfile.mkdtemp(prefix="hiking_web_mock_")
    shutil.copy(WEB, os.path.join(serve, "index.html"))
    if args.map:
        text = open(args.map).read()
        image = [l.split(":", 1)[1].strip().strip("'\"") for l in text.splitlines() if l.strip().startswith("image:")][0]
        src = image if os.path.isabs(image) else os.path.join(os.path.dirname(os.path.abspath(args.map)), image)
        shutil.copy(src, os.path.join(serve, os.path.basename(src)))
        with open(os.path.join(serve, "map.yaml"), "w") as fh:
            fh.write("\n".join(("image: " + os.path.basename(src)) if l.strip().startswith("image:") else l
                               for l in text.splitlines()) + "\n")
    else:
        write_demo_map(serve)

    start = None
    if args.start:
        sx, sy, sa = (float(v) for v in args.start.split(","))
        start = (sx, sy, math.radians(sa))
    print("building the planner grid ...", flush=True)
    sim = SimBridge(Grid(os.path.join(serve, "map.yaml")), start=start, person_s=args.person_s)
    sim.start()
    robot = SimAdapter(sim)

    handler = functools.partial(http.server.SimpleHTTPRequestHandler, directory=serve)
    handler.log_message = lambda *a: None
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", args.http), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("127.0.0.1", args.ws))
    srv.listen(5)
    print("mock goal page: http://localhost:%d/   (fake rosbridge ws://localhost:%d, simulated robot, NOT ROS)"
          % (args.http, args.ws), flush=True)
    try:
        while True:
            conn, _ = srv.accept()
            Client(conn, robot, args.log).start()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
