"""Offline simulation around the REAL bridge logic (hiking_nav_core): goal-page demo and scenario tests.

NOT a robot model and NOT ROS. What is real and what is stand-in:
  real       Navigator, PathFollower, Clearance, HealthMonitor, path_in_robot from hiking_nav_core,
             wired like wk_hiking_bridge.tick(): an unhealthy cycle (path_stale, loc_suspect, ...)
             sends zero and calls Navigator.interrupt(); every command is fed back to
             HealthMonitor.command_sample(). So the same turn -> straight -> settle decisions,
             the 0.6 / 1.5 m forward zones, wait 3 s then detour within 1 m, blocked_long.
  stand-in   static_planner -> A* on the map grid with an inflation-like cost
             (lethal inside 0.25 m of an occupied cell, cost decaying to 1.0 m,
             unknown cells planned as FREE like WK's track_unknown_space: false);
             move_base live plan -> the same A* on the static grid PLUS an obstacle layer
             (ObstacleLayer): a scan endpoint within obstacle_range marks its cell, a beam that
             passes a marked cell within raytrace_range clears it - costmap_2d's ObstacleLayer
             with inf_is_valid: true (config/move_base_overrides.yaml). Nothing else clears it:
             the bridge only calls make_plan, so move_base never runs its clearing recovery, and
             WK's costmap_clear node only reacts to /initialpose. Cells nobody looks at from
             close enough stay as ghosts;
             lidar /scan -> rays cast in the grid and the scripted shapes (sees painted no-go
             cells too, which a real lidar would not for an 8 cm step);
             Hiking -> first-order lag (forward 0.4 s, turn 0.23 s = ~7.9 deg coast). With a
             seed also a speed gain 0.94-1.10, heading drift +-2 deg/s and lateral creep
             +-3 cm/s while walking (ASSUMED, as test_bridge_core.Plant) and localization noise
             (0.02 m, 0.5 deg); otherwise exact and noise-free;
             a scripted person who stands on the route for person_s seconds, plus any shapes a
             test puts in the world (boxes, more people).
Python stdlib only (3.8+).
"""
import heapq
import math
import os
import random
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from hiking_nav_core import Clear, Clearance, HealthMonitor, Navigator, path_in_robot, wrap  # noqa: E402

INSCRIBED_M = 0.25
INFLATION_M = 1.0
PERSON_R = 0.25
SQRT2 = math.sqrt(2.0)


# ------------------------------------------------------------------ shapes in the world
class Disc(object):
    """A person (or a round obstacle) the lidar sees; not in the static map."""

    def __init__(self, x, y, r=PERSON_R):
        self.x, self.y, self.r = float(x), float(y), float(r)

    def dist(self, x, y):
        return math.hypot(x - self.x, y - self.y) - self.r


class Box(object):
    """An axis-aligned box the lidar sees; not in the static map."""

    def __init__(self, x0, y0, x1, y1):
        self.x0, self.x1 = min(x0, x1), max(x0, x1)
        self.y0, self.y1 = min(y0, y1), max(y0, y1)

    def dist(self, x, y):
        return math.hypot(max(self.x0 - x, 0.0, x - self.x1), max(self.y0 - y, 0.0, y - self.y1))


# ------------------------------------------------------------------ grid
def parse_pgm(data):
    pos, tokens = 0, []
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while data[pos:pos + 1] not in (b"\n", b""):
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos].decode())
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == "P5":
        return w, h, maxval, data[pos + 1:pos + 1 + w * h]
    if magic == "P2":
        return w, h, maxval, bytes(int(v) for v in data[pos:].split()[:w * h])
    raise ValueError("not a PGM: " + magic)


def parse_yaml(text):
    out = {}
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if ":" not in line:
            continue
        key, value = (s.strip() for s in line.split(":", 1))
        value = value.strip("'\"")
        if value.startswith("["):
            value = [float(v) for v in value.strip("[]").split(",")]
        else:
            try:
                value = float(value)
            except ValueError:
                pass
        out[key] = value
    return out


class Grid(object):
    """map_server semantics: occupied if occupancy probability > occupied_thresh."""

    unknown = None

    def __init__(self, yaml_path=None):
        if yaml_path is None:          # Grid.from_rects fills it in
            return
        meta = parse_yaml(open(yaml_path).read())
        image = str(meta["image"])
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
        w, h, maxval, px = parse_pgm(open(image, "rb").read())
        negate = int(meta.get("negate", 0)) == 1
        occ_t = float(meta.get("occupied_thresh", 0.65))
        free_t = float(meta.get("free_thresh", 0.196))
        occ = bytearray(w * h)
        self.unknown = bytearray(w * h)        # only keeps the default start inside the mapped area
        for i, v in enumerate(px):
            p = v / maxval if negate else (maxval - v) / maxval
            occ[i] = 1 if p > occ_t else 0
            self.unknown[i] = 1 if free_t <= p <= occ_t else 0
        self._setup(w, h, float(meta["resolution"]), float(meta["origin"][0]), float(meta["origin"][1]), occ)

    @classmethod
    def from_rects(cls, size, rects, res=0.05, origin=(0.0, 0.0)):
        """size (width_m, height_m); rects [(x0, y0, x1, y1), ...] occupied, metres in the map frame."""
        g = cls()
        w, h = int(round(size[0] / res)), int(round(size[1] / res))
        ox, oy = float(origin[0]), float(origin[1])
        occ = bytearray(w * h)
        for row in range(h):
            y = oy + (h - 1 - row + 0.5) * res
            for col in range(w):
                x = ox + (col + 0.5) * res
                if any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in rects):
                    occ[row * w + col] = 1
        g._setup(w, h, float(res), ox, oy, occ)
        return g

    def _setup(self, w, h, res, ox, oy, occ):
        self.w, self.h, self.res, self.ox, self.oy, self.occ = w, h, res, ox, oy, occ
        self.dist = self._distance_field(INFLATION_M + 0.2)

    def cell(self, x, y):
        c, rb = int(math.floor((x - self.ox) / self.res)), int(math.floor((y - self.oy) / self.res))
        if 0 <= c < self.w and 0 <= rb < self.h:
            return (self.h - 1 - rb) * self.w + c
        return None

    def centre(self, i):
        r, c = divmod(i, self.w)
        return self.ox + (c + 0.5) * self.res, self.oy + (self.h - 1 - r + 0.5) * self.res

    def _distance_field(self, cap, sources=None):
        """Metres to the nearest source cell (default: occupied cells), 8-connected Dijkstra, capped."""
        inf = float("inf")
        dist = [inf] * (self.w * self.h)
        heap = []
        for i in (range(len(self.occ)) if sources is None else sources):
            if sources is not None or self.occ[i]:
                dist[i] = 0.0
                heap.append((0.0, i))
        heapq.heapify(heap)
        while heap:
            d, i = heapq.heappop(heap)
            if d > dist[i] or d > cap:
                continue
            for j, step in self._neighbours(i):
                nd = d + step
                if nd < dist[j]:
                    dist[j] = nd
                    heapq.heappush(heap, (nd, j))
        return dist

    def _neighbours(self, i):
        r, c = divmod(i, self.w)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                rr, cc = r + dr, c + dc
                if 0 <= rr < self.h and 0 <= cc < self.w:
                    yield rr * self.w + cc, self.res * (SQRT2 if dr and dc else 1.0)

    def clearance_at(self, i, person=None, extra=None):
        d = self.dist[i]
        if extra is not None:
            d = min(d, extra[i])
        if person is not None:
            x, y = self.centre(i)
            d = min(d, math.hypot(x - person[0], y - person[1]) - PERSON_R)
        return d

    def plan(self, start, goal, person=None, marked=None):
        """A* like global_planner on a costmap: None if no path. Points in metres.

        person: an oracle disc (old demo behaviour); marked: obstacle-layer cells.
        """
        extra = self._distance_field(INFLATION_M + 0.2, marked) if marked else None
        si, gi = self.cell(*start), self.cell(*goal)
        if si is None or gi is None or self.clearance_at(gi, person, extra) < INSCRIBED_M:
            return None

        def factor(i):
            d = self.clearance_at(i, person, extra)
            if d < INSCRIBED_M:
                return None if i != si else 1.0           # the robot's own cell is always passable
            if d >= INFLATION_M:
                return 1.0
            return 1.0 + 4.0 * math.exp(-3.0 * (d - INSCRIBED_M))

        gx, gy = self.centre(gi)
        best = {si: 0.0}
        prev = {}
        heap = [(0.0, 0.0, si)]
        while heap:
            _f, g, i = heapq.heappop(heap)
            if i == gi:
                cells = [i]
                while cells[-1] in prev:
                    cells.append(prev[cells[-1]])
                pts = [self.centre(k) for k in reversed(cells)]
                return [tuple(start)] + pts[1:-1] + [tuple(goal)]
            if g > best.get(i, float("inf")):
                continue
            for j, step in self._neighbours(i):
                fj = factor(j)
                if fj is None:
                    continue
                ng = g + step * fj
                if ng < best.get(j, float("inf")):
                    best[j], prev[j] = ng, i
                    x, y = self.centre(j)
                    heapq.heappush(heap, (ng + math.hypot(gx - x, gy - y), ng, j))
        return None

    def scan_ranges(self, pose, shapes=(), beams=180, max_r=5.0):
        """Ray-cast 'lidar': [(beam angle in the robot frame, range or None), ...], range_min 0.2."""
        x0, y0, yaw = pose
        res, out = self.res, []
        for k in range(beams):
            rel = 2.0 * math.pi * k / beams
            ca, sa = math.cos(yaw + rel), math.sin(yaw + rel)
            r, hit = 0.2, None
            while r <= max_r:
                x, y = x0 + r * ca, y0 + r * sa
                i = self.cell(x, y)
                if i is None:
                    break
                if self.occ[i]:
                    hit = r
                    break
                step = self.dist[i] - 1.5 * res       # free radius around this point (static map)
                for s in shapes:
                    d = s.dist(x, y)
                    if d <= 0.0:
                        hit = r
                        break
                    step = min(step, d)
                if hit is not None:
                    break
                r += min(max(step, 0.8 * res), 1.0)
            out.append((rel, hit))
        return out

    def scan(self, pose, person=None, beams=180, max_r=5.0):
        """Obstacle points in the robot frame (like /scan in base_link)."""
        shapes = [] if person is None else [Disc(person[0], person[1])]
        return [(r * math.cos(a), r * math.sin(a))
                for a, r in self.scan_ranges(pose, shapes, beams, max_r) if r is not None]


class ObstacleLayer(object):
    """costmap_2d ObstacleLayer stand-in for the one LaserScan source (2dscan in move_base_overrides.yaml).

    Marking: an endpoint within obstacle_range marks its cell (static-occupied cells are left
    to the static layer). Clearing: a marked cell within raytrace_range is cleared when the
    beam towards it reaches past it, or returns nothing (inf_is_valid: true). Checked per
    marked cell against the nearest beam, i.e. as if the beams were as dense as the real
    0.007 rad scan.
    """

    def __init__(self, grid, obstacle_range=3.0, raytrace_range=3.5):
        self.grid = grid
        self.obstacle_range, self.raytrace_range = float(obstacle_range), float(raytrace_range)
        self.marked = set()

    def update(self, pose, ranges):
        """pose: where the costmap believes the sensor is (the localization, not the truth)."""
        g, (x0, y0, yaw) = self.grid, pose
        n = len(ranges)
        if not n:
            return
        if self.marked:
            step = 2.0 * math.pi / n
            for i in list(self.marked):
                cx, cy = g.centre(i)
                d = math.hypot(cx - x0, cy - y0)
                if d > self.raytrace_range:
                    continue
                r = ranges[int(round(wrap(math.atan2(cy - y0, cx - x0) - yaw) / step)) % n][1]
                if r is None or r > d + 0.5 * g.res:
                    self.marked.discard(i)
        for rel, r in ranges:
            if r is None or r > self.obstacle_range:
                continue
            i = g.cell(x0 + r * math.cos(yaw + rel), y0 + r * math.sin(yaw + rel))
            if i is not None and not g.occ[i]:
                self.marked.add(i)

    def mark_box(self, x0, y0, x1, y1):
        """Pre-mark cells, e.g. ghosts left from an earlier leg."""
        g = self.grid
        for i in range(g.w * g.h):
            x, y = g.centre(i)
            if x0 <= x <= x1 and y0 <= y <= y1 and not g.occ[i]:
                self.marked.add(i)

    def count_in(self, x0, y0, x1, y1):
        return sum(1 for i in self.marked
                   if x0 <= self.grid.centre(i)[0] <= x1 and y0 <= self.grid.centre(i)[1] <= y1)


class VirtualClock(object):
    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t


# ------------------------------------------------------------------ simulated bridge
class SimBridge(object):
    """Same loop as wk_hiking_bridge.tick(), with the stand-ins above.

    world(sim, now) -> extra shapes the lidar sees this tick (boxes, people).
    costmap=False (default: the goal-page demo and tests/test_nav_sim.py) plans the
    live path around the scripted person as an oracle disc; costmap=True goes
    through ObstacleLayer, which only knows the side of a person the lidar saw
    (tests/test_detour_*.py).
    """

    RATE_HZ = 20.0

    def __init__(self, grid, start=None, person_s=8.0, clock=time.monotonic, seed=None, world=None,
                 person_trigger_m=2.2, costmap=False, scan_hz=10.0, beams=180,
                 obstacle_range=3.0, raytrace_range=3.5, nav_params=None, health=None):
        self.grid = grid
        self.clock = clock
        self.lock = threading.Lock()
        self.nav = Navigator(params=nav_params)
        self.clearance = Clearance()
        self.health = health or HealthMonitor()
        self.session = "sim%05d" % (id(self) % 100000)   # like PacketEncoder.session
        self.layer = ObstacleLayer(grid, obstacle_range, raytrace_range) if costmap else None
        self.world = world
        self.person_s = float(person_s)
        self.person_trigger_m = float(person_trigger_m)
        self.scan_every = max(1, int(round(self.RATE_HZ / scan_hz)))
        self.beams = int(beams)
        if start is None:
            start = self._default_start()
        self.x, self.y, self.yaw = start
        self.v = self.w = 0.0
        self.vx = self.wz = 0.0
        rng = None if seed is None else random.Random(seed)
        self.rng = rng
        self.v_gain = 1.0 if rng is None else rng.uniform(0.94, 1.10)
        self.drift = 0.0 if rng is None else rng.uniform(-0.035, 0.035)     # rad/s while walking
        self.lateral = 0.0 if rng is None else rng.uniform(-0.03, 0.03)     # m/s while walking
        self.turn_lag = 0.23 if rng is None else rng.uniform(0.20, 0.26)
        self.loc_offset = (0.0, 0.0, 0.0)    # a test may slide the localization
        self.points, self.ranges, self.shapes = [], [], []
        self.person, self.person_spot, self.person_until = None, None, None
        self.record, self.plan_error = {}, None
        self.last_offer, self.tick_n = None, 0
        self.offers = []                     # (time, offer) of every live plan

    def _default_start(self):
        # first known-free cell with 0.6 m clearance, scanning from the lower left
        for i in sorted(range(len(self.grid.dist)), key=lambda k: (-(k // self.grid.w), k % self.grid.w)):
            if self.grid.dist[i] >= 0.6 and not (self.grid.unknown and self.grid.unknown[i]):
                x, y = self.grid.centre(i)
                return (x, y, 0.0)
        raise ValueError("map has no free space")

    def measured(self):
        """The localization: truth + offset (+ noise with a seed)."""
        ox, oy, oa = self.loc_offset
        x, y, yaw = self.x + ox, self.y + oy, self.yaw + oa
        if self.rng is not None:
            x += self.rng.gauss(0.0, 0.02)
            y += self.rng.gauss(0.0, 0.02)
            yaw += self.rng.gauss(0.0, math.radians(0.5))
        return (x, y, wrap(yaw))

    # -- page commands
    def set_goal(self, x, y, yaw):
        with self.lock:
            refused = self.nav.set_goal((x, y, yaw))
            if refused is None:
                self.health.reset_loc_suspect(self.clock())   # like the bridge's _on_goal
            self.person, self.person_spot, self.person_until = None, None, None
            return refused

    def cancel(self):
        with self.lock:
            self.nav.cancel()
            self.person = self.person_spot = self.person_until = None

    # -- planner thread (1 Hz, like the bridge)
    def planner_cycle(self):
        with self.lock:
            pose = self.measured()
            route_req = self.nav.route_request(self.clock())
            plan_req = self.nav.plan_request()
            person = self.person
            marked = None if self.layer is None else set(self.layer.marked)
        if route_req is not None:
            ok = self.grid.plan(pose[:2], route_req[1][:2]) is not None     # static map only
            with self.lock:
                self.nav.set_route(route_req[0], [] if ok else None, self.clock())
            return
        if plan_req is None:
            return
        goal_id, idx, target, _yaw, need_nominal = plan_req
        if need_nominal:
            nominal = self.grid.plan(pose[:2], target) or []
            with self.lock:
                self.nav.offer_nominal(goal_id, idx, nominal)
                if nominal and self.person_spot is None and self.person_s > 0:
                    self.person_spot = self._pick_person_spot(nominal)
        if self.layer is None:
            live = self.grid.plan(pose[:2], target, person) or []
        else:
            live = self.grid.plan(pose[:2], target, marked=marked) or []
        with self.lock:
            now = self.clock()
            self.last_offer = self.nav.offer_path(goal_id, idx, live, now)
            self.offers.append((now, self.last_offer))
            self.plan_error = None if live else "empty_plan"

    @staticmethod
    def _pick_person_spot(path):
        """Somewhere around 55 % of a route of at least 3 m (else no person)."""
        total = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))
        if total < 3.0:
            return False
        run = 0.0
        for a, b in zip(path, path[1:]):
            run += math.hypot(b[0] - a[0], b[1] - a[1])
            if run >= 0.55 * total:
                return b
        return False

    # -- control tick (20 Hz)
    def tick(self):
        dt = 1.0 / self.RATE_HZ
        now = self.clock()
        with self.lock:
            true_pose = (self.x, self.y, self.yaw)
            spot = self.person_spot
            if spot and self.person is None and self.person_until is None and \
                    math.hypot(spot[0] - true_pose[0], spot[1] - true_pose[1]) < self.person_trigger_m:
                self.person, self.person_until = spot, now + self.person_s
            if self.person is not None and now >= self.person_until:
                self.person = None
            person = self.person
            shapes = ([] if person is None else [Disc(person[0], person[1])]) + \
                (list(self.world(self, now)) if self.world is not None else [])
            self.shapes = shapes
            pose = self.measured()
            if self.tick_n % self.scan_every == 0:
                self.ranges = self.grid.scan_ranges(true_pose, shapes, self.beams)
                self.points = [(r * math.cos(a), r * math.sin(a)) for a, r in self.ranges if r is not None]
                if self.layer is not None:
                    self.layer.update(pose, self.ranges)
            self.tick_n += 1
            # wk_hiking_bridge.tick(): health first, then the navigator
            self.health.pose_sample(now, pose)
            bad = self.health.check(now, 0.05, 0.05, self.nav.path_age(now), True, 0.0,
                                    need_path=self.nav.needs_path(), goal_active=self.nav.goal is not None)
            fwd_path = self.nav.forward_path()
            ahead = [] if fwd_path is None else path_in_robot(pose, fwd_path, self.clearance.forward_far_m + 0.5)
            fwd, turn, nearest = self.clearance.evaluate(self.points, path_ahead=ahead)
            if bad is None:
                vx, wz, why = self.nav.step(now, pose, Clear(fwd, turn, True))
                if self.health.loc_suspect is not None and not (vx or wz):
                    why = "loc_suspect_idle"
            else:
                self.nav.interrupt(now)
                vx, wz, why = 0.0, 0.0, bad
            self.health.command_sample(now, vx, wz, adopted=bad is None)
            # Hiking stand-in: forward lag 0.4 s, turn lag ~0.23 s (+ seeded drift and creep)
            self.v += (vx * self.v_gain - self.v) * dt / 0.4
            self.w += (wz - self.w) * dt / self.turn_lag
            walking = self.v > 0.05
            self.yaw = wrap(self.yaw + (self.w + (self.drift if walking else 0.0)) * dt)
            lat = self.lateral if walking else 0.0
            self.x += (self.v * math.cos(self.yaw) - lat * math.sin(self.yaw)) * dt
            self.y += (self.v * math.sin(self.yaw) + lat * math.cos(self.yaw)) * dt
            f = self.nav.follower
            self.record = {
                "t": now, "pose": list(pose), "true_pose": [self.x, self.y, self.yaw], "pose_age": 0.05,
                "vx": vx, "wz": wz, "health": bad is None,
                "why": why, "sent": False, "state": f.state, "final": f.final,
                "err_deg": None if f.last_error is None else math.degrees(f.last_error),
                "fwd_clear": fwd, "fwd_block": self.clearance.block, "turn_clear": turn, "fwd_high": True,
                "nearest_m": nearest, "nearest_high_m": None,
                "goal": None if self.nav.goal is None else list(self.nav.goal),
                "path_len": len(self.nav.path), "plan_error": self.plan_error, "offer": self.last_offer,
                "nav": self.nav.status(now), "loc_ok": True, "icp": None, "reloc_ok": True,
                "loc_suspect": self.health.loc_suspect is not None, "loc_suspect_info": self.health.loc_suspect,
                "still_moved": self.health.still_moved, "session": self.session,
                "clock_offset_s": 0.0, "jumps": self.health.jumps, "turns": f.turns, "straights": f.straights,
                "marked": None if self.layer is None else len(self.layer.marked),
                "sim": True, "sim_person": None if person is None else [person[0], person[1], PERSON_R]}

    def state(self):
        with self.lock:
            return dict(self.record)

    def plan_points(self):
        with self.lock:
            return list(self.nav.path) if self.nav.goal is not None else []

    def start(self):
        def control():
            period, nxt = 1.0 / self.RATE_HZ, time.monotonic()
            while True:
                self.tick()
                nxt += period
                time.sleep(max(0.0, nxt - time.monotonic()))

        def planner():
            while True:
                time.sleep(1.0)
                try:
                    self.planner_cycle()
                except Exception as exc:     # demo: keep going, show it on the page
                    self.plan_error = "sim_planner:" + type(exc).__name__
        threading.Thread(target=control, daemon=True).start()
        threading.Thread(target=planner, daemon=True).start()


def run_virtual(sim, clock, limit_s, plan_period=1.0, stop=None, on_tick=None):
    """Drive a SimBridge built with clock=VirtualClock on virtual time; returns every tick's record.

    stop(record) -> True ends the run after that tick (default: arrived). on_tick(sim, record)
    runs after each tick (tests use it to move people, slide the localization, ...).
    """
    stop = stop or (lambda r: r["why"] == "arrived")
    trace, last_plan = [], None
    start_t = clock.t
    for k in range(int(limit_s * SimBridge.RATE_HZ)):
        clock.t = start_t + k / SimBridge.RATE_HZ
        if last_plan is None or clock.t - last_plan >= plan_period - 1e-9:
            sim.planner_cycle()
            last_plan = clock.t
        sim.tick()
        rec = sim.record
        trace.append(rec)
        if on_tick is not None:
            on_tick(sim, rec)
        if stop(rec):
            break
    return trace
