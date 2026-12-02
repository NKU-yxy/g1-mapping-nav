"""Patrol layer above the WK -> Hiking bridge: frozen map bundle, route, mission state machine.

Pure logic, no ROS (Python 3.8+, PyYAML optional: JSON route files work without it).
The ROS node is patrol_runner.py; the offline checker is tools/route_lint.py.

Map bundle (one directory, frozen after tools/route_lint.py --freeze):
    map.pcd              FAST-LIO map for relocalization
    map.pgm / map.yaml   2D map for the static planner (annotated: no-go painted black)
    map_body_seed.json   map->body pose measured at the floor start mark
    route.yaml           start mark + waypoints + blocked policy (format below)
    MANIFEST.sha256      sha256 of the five files above; the runner refuses a mismatch

route.yaml:
    version: 1
    start: {x: 0.0, y: 0.0, yaw_deg: 90}         # floor start mark (map frame, base_link)
    waypoints:
      - {name: rack_A, x: 1.5, y: 0.2, yaw_deg: 0, dwell_s: 5}
    on_blocked: {alarm_s: 30, alarm_every_s: 30, pause_s: 120, pause_every_s: 60}
    no_route_skip_s: 15
Every route ends by walking back to `start`, so the seed pose is valid at the next boot.

What moves the robot is unchanged: the bridge's 20 Hz packets, used by Hiking only in
AUTO_NAV (entered by the operator with L1). This layer only chooses goals, and starts a
patrol only on an AUTO_NAV entry it saw itself (an explicit operator action).
"""
import hashlib
import json
import math
import os
import re

ROUTE_VERSION = 1
BUNDLE_FILES = ("map.pcd", "map.pgm", "map.yaml", "map_body_seed.json", "route.yaml")
MANIFEST = "MANIFEST.sha256"
# manual_sequence.py HIKING_PHASES: the Hiking policy is walking (the robot may have moved).
HIKING_PHASES = ("MANUAL_HIKING_ZERO", "MANUAL_HIKING", "MANUAL_STOP_WAIT", "DEPTH_HOLD", "AUTO_NAV")


class RouteError(ValueError):
    pass


class Waypoint(object):
    def __init__(self, name, x, y, yaw=None, dwell_s=0.0):
        self.name, self.x, self.y, self.yaw, self.dwell_s = name, x, y, yaw, dwell_s

    def goal(self):
        return (self.x, self.y, self.yaw)

    def __repr__(self):
        return "Waypoint(%s, %.2f, %.2f)" % (self.name, self.x, self.y)


class Route(object):
    def __init__(self, start, waypoints, alarm_s=30.0, alarm_every_s=30.0, pause_s=120.0,
                 pause_every_s=60.0, no_route_skip_s=15.0):
        self.start, self.waypoints = start, list(waypoints)
        self.alarm_s, self.alarm_every_s = alarm_s, alarm_every_s
        self.pause_s, self.pause_every_s = pause_s, pause_every_s
        self.no_route_skip_s = no_route_skip_s

    def legs(self):
        """Waypoints, then back to the start mark."""
        home = Waypoint("start", self.start.x, self.start.y, self.start.yaw, 0.0)
        return self.waypoints + [home]


def _num(value, what, lo=None, hi=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise RouteError("%s must be a finite number" % what)
    if (lo is not None and value < lo) or (hi is not None and value > hi):
        raise RouteError("%s=%s out of range [%s, %s]" % (what, value, lo, hi))
    return float(value)


def _pose(entry, what, need_yaw):
    if not isinstance(entry, dict):
        raise RouteError("%s must be a mapping" % what)
    unknown = set(entry) - {"name", "x", "y", "yaw_deg", "dwell_s"}
    if unknown:
        raise RouteError("%s: unknown keys %s" % (what, sorted(unknown)))
    x, y = _num(entry.get("x"), what + ".x"), _num(entry.get("y"), what + ".y")
    yaw = entry.get("yaw_deg")
    if yaw is None and need_yaw:
        raise RouteError("%s.yaw_deg is required" % what)
    yaw = None if yaw is None else math.radians(_num(yaw, what + ".yaw_deg", -360, 360))
    return x, y, yaw


def parse_route(data):
    if not isinstance(data, dict):
        raise RouteError("route must be a mapping")
    unknown = set(data) - {"version", "start", "waypoints", "on_blocked", "no_route_skip_s"}
    if unknown:
        raise RouteError("unknown top-level keys %s" % sorted(unknown))
    if data.get("version") != ROUTE_VERSION:
        raise RouteError("version must be %d" % ROUTE_VERSION)
    sx, sy, syaw = _pose(data.get("start"), "start", need_yaw=True)
    start = Waypoint("start", sx, sy, syaw)
    raw = data.get("waypoints")
    if not isinstance(raw, list) or not raw:
        raise RouteError("waypoints must be a non-empty list")
    if len(raw) > 100:
        raise RouteError("at most 100 waypoints")
    waypoints, names = [], set()
    for k, entry in enumerate(raw):
        what = "waypoints[%d]" % k
        x, y, yaw = _pose(entry, what, need_yaw=False)
        name = entry.get("name") or "wp%d" % (k + 1)
        if not isinstance(name, str) or not re.match(r"^[A-Za-z0-9_\-]{1,32}$", name) or name == "start":
            raise RouteError("%s.name must be 1-32 chars [A-Za-z0-9_-], not 'start'" % what)
        if name in names:
            raise RouteError("duplicate waypoint name %s" % name)
        names.add(name)
        dwell = _num(entry.get("dwell_s", 0.0), what + ".dwell_s", 0.0, 600.0)
        waypoints.append(Waypoint(name, x, y, yaw, dwell))
    ob = data.get("on_blocked", {}) or {}
    if not isinstance(ob, dict) or set(ob) - {"alarm_s", "alarm_every_s", "pause_s", "pause_every_s"}:
        raise RouteError("on_blocked keys: alarm_s, alarm_every_s, pause_s, pause_every_s")
    alarm_s = _num(ob.get("alarm_s", 30.0), "on_blocked.alarm_s", 1.0, 3600.0)
    pause_s = _num(ob.get("pause_s", 120.0), "on_blocked.pause_s", alarm_s, 7200.0)
    return Route(start, waypoints, alarm_s=alarm_s,
                 alarm_every_s=_num(ob.get("alarm_every_s", 30.0), "on_blocked.alarm_every_s", 5.0, 3600.0),
                 pause_s=pause_s,
                 pause_every_s=_num(ob.get("pause_every_s", 60.0), "on_blocked.pause_every_s", 5.0, 3600.0),
                 no_route_skip_s=_num(data.get("no_route_skip_s", 15.0), "no_route_skip_s", 6.0, 600.0))


def load_route(path):
    with open(path, encoding="utf-8") as fh:
        text = fh.read()
    if str(path).endswith(".json"):
        return parse_route(json.loads(text))
    import yaml   # PyYAML: present on PC2 (bridge) and the laptop
    return parse_route(yaml.safe_load(text))


# ------------------------------------------------------------------ bundle manifest
def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def manifest_lines(bundle):
    lines = []
    for name in BUNDLE_FILES:
        path = os.path.join(bundle, name)
        if not os.path.isfile(path):
            raise RouteError("bundle is missing " + name)
        lines.append("%s  %s" % (sha256_file(path), name))
    return lines


def write_manifest(bundle):
    lines = manifest_lines(bundle)
    with open(os.path.join(bundle, MANIFEST), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    return lines


def verify_manifest(bundle):
    """[] if the bundle matches its frozen manifest, else a list of problems."""
    path = os.path.join(bundle, MANIFEST)
    if not os.path.isfile(path):
        return ["not frozen: %s missing (run tools/route_lint.py --freeze)" % MANIFEST]
    try:
        with open(path) as fh:
            want = dict(line.split("  ", 1)[::-1] for line in fh.read().splitlines() if line.strip())
        have = dict(line.split("  ", 1)[::-1] for line in manifest_lines(bundle))
    except (RouteError, ValueError, OSError) as exc:
        return [str(exc)]
    problems = ["%s changed since freeze" % n for n in BUNDLE_FILES if want.get(n) != have.get(n)]
    return problems + ["manifest lists unknown file %s" % n for n in sorted(set(want) - set(have))]


def bundle_id(bundle):
    """Short id of a frozen bundle for logs (first 12 hex of the manifest's own hash)."""
    path = os.path.join(bundle, MANIFEST)
    return sha256_file(path)[:12] if os.path.isfile(path) else None


# ------------------------------------------------------------------ Hiking status (read only)
def latest_status_file(runs_dir):
    """runs/direct_live_rNNNNNN_*/session/status.json of the highest round, or None."""
    best, best_round = None, -1
    try:
        names = os.listdir(runs_dir)
    except OSError:
        return None
    for name in names:
        m = re.match(r"^direct_live_r(\d+)_", name)
        if not m:
            continue
        path = os.path.join(runs_dir, name, "session", "status.json")
        if int(m.group(1)) > best_round and os.path.isfile(path):
            best, best_round = path, int(m.group(1))
    return best


def read_hiking_phase(path, now, max_age_s=2.0):
    """(phase, why). phase is None unless a live supervisor wrote it within max_age_s.

    `t` in status.json is the supervisor's time.monotonic(): the same CLOCK_MONOTONIC as
    ours on one host, so the age is meaningful only when both run on PC2.
    """
    if path is None:
        return None, "no_session"
    try:
        with open(path) as fh:
            status = json.load(fh)
        t = float(status["t"])
    except (OSError, ValueError, KeyError, TypeError):
        return None, "status_unreadable"
    if status.get("session_finished") or status.get("stop_at") is not None:
        return None, "session_stopping"
    if not math.isfinite(t) or now - t > max_age_s or now - t < -1.0:
        return None, "status_stale"
    phase = status.get("phase")
    return (phase if isinstance(phase, str) else None), "ok"


# ------------------------------------------------------------------ "has the robot left the start mark?"
def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class WalkTracker(object):
    """Is the bundle seed (= the floor start mark) still a valid relocalization guess?

    The seed is only true while the robot stands where it booted. Before the second review
    (2026-11-30) any Hiking phase counted as walked (MANUAL_HIKING_ZERO is stepping on the
    spot), so an early L1 disabled the seed for good, and the flag lived in the process only,
    so a restarted node would seed the start mark mid-route. Now walked is, in this order:
      marker   a marker file for this boot exists (written whenever walked is decided; keep it
               on a tmpfs such as /run/user/<uid>, so only a reboot clears it)
      patrol   the patrol sent a goal (the robot drove)
      odometry never localized in this process yet: before the relocalization WK publishes
               map->local = identity, so the bridge pose is FAST-LIO odometry from the boot
               pose; moved > walk_m or turned > walk_rad from the first pose seen = walked
      away     localized and more than away_m from the start mark
      phase    no bridge pose to measure, and a phase that walks on commands (MANUAL_HIKING,
               AUTO_NAV) was seen: the conservative old rule, only when blind
    Never cleared within a boot. A WK restart resets FAST-LIO odometry to wherever the robot
    is; the marker is what remembers it had walked before that.
    """

    WALKING_PHASES = ("MANUAL_HIKING", "AUTO_NAV")

    def __init__(self, start, marker=None, walk_m=0.3, walk_rad=math.radians(15.0), away_m=0.5,
                 loc_settle_s=2.0):
        self.start, self.marker = start, marker
        self.walk_m, self.walk_rad, self.away_m = walk_m, walk_rad, away_m
        # loc_ok can turn true a lidar frame before the TF moves to the new localization
        self.loc_settle_s, self.loc_since = loc_settle_s, None
        self.walked, self.why = False, None
        self.ever_localized = False
        self.origin_yaw = None
        if marker and os.path.isfile(marker):
            self.walked, self.why = True, "marker"

    def mark(self, why):
        if self.walked:
            return False
        self.walked, self.why = True, why
        if self.marker:
            try:
                os.makedirs(os.path.dirname(self.marker) or ".", exist_ok=True)
                with open(self.marker, "w") as fh:
                    fh.write(json.dumps({"why": why}) + "\n")
            except OSError:
                pass   # still walked in this process
        return True

    def update(self, now, phase, bridge_ok, bridge):
        """Returns True when walked became true on this call."""
        if self.walked:
            return False
        pose = bridge.get("pose") if bridge_ok and bridge else None
        if pose and len(pose) >= 3 and pose[0] is not None and bridge.get("loc_ok") is True:
            self.ever_localized = True
            if self.loc_since is None:
                self.loc_since = now
            if now - self.loc_since < self.loc_settle_s:
                return False
            if self.start is not None and math.hypot(pose[0] - self.start.x, pose[1] - self.start.y) > self.away_m:
                return self.mark("away_from_start")
            return False
        self.loc_since = None
        if not pose or len(pose) < 3 or pose[0] is None or self.ever_localized:
            # Blind: no pose, or the localization was lost after it worked (WK may have
            # restarted, so the pose is no odometry from the boot pose any more).
            if phase in self.WALKING_PHASES:
                return self.mark("unmeasured:" + phase)
            return False
        if self.origin_yaw is None:
            self.origin_yaw = pose[2]
        if math.hypot(pose[0], pose[1]) > self.walk_m or abs(wrap(pose[2] - self.origin_yaw)) > self.walk_rad:
            return self.mark("odometry")
        return False


# ------------------------------------------------------------------ mission state machine
class PatrolParams(object):
    def __init__(self, **kw):
        self.bridge_ttl_s = 1.0        # /hiking_nav/state older than this = bridge down
        self.goal_bind_s = 3.0         # the bridge must echo our goal within this
        self.goal_retries = 3
        # Hiking phase unreadable (status.json stale / unreadable) this long in GOTO/DWELL: pause.
        # Shorter gaps keep the goal and wait; an unknown phase is never an AUTO_NAV entry.
        self.phase_unknown_pause_s = 5.0
        self.loc_warn_every_s = 60.0
        # GOTO progress watchdog: the goal distance must shrink by progress_m within progress_s.
        self.progress_s = 120.0
        self.progress_m = 0.3
        self.match_m = 1e-3
        for key, value in kw.items():
            if not hasattr(self, key):
                raise KeyError("unknown patrol parameter " + key)
            setattr(self, key, int(value) if key == "goal_retries" else float(value))


class PatrolRunner(object):
    """route + (now, Hiking phase, bridge state) -> actions.

    Actions: ("goal", (x, y, yaw|None)), ("cancel",), ("say", text), ("event", dict).
    States: WAIT_LOC -> READY -> GOTO <-> DWELL -> ... -> DONE; PAUSED when AUTO_NAV is left
    (or the Hiking phase is unreadable for phase_unknown_pause_s). An entry is AUTO_NAV after a
    known other phase; an unreadable status (phase None) never counts. While the bridge reports
    loc_suspect no new goal is sent from GOTO or DWELL: only takeover + L1 resumes.
    Blocked = the bridge already holds zero (and detours within 1 m itself); here it only
    raises voice alarms and a PAUSED_BLOCKED label, the goal stays so a cleared path resumes.

    Second review 2026-11-30 (voice is the only operator channel, so no zero-speed hold may be
    silent for long):
      * fault watchdog: the bridge unhealthy (path_stale, scan_stale, tf_clock_offset, ...) or
        healthy without a plan (routing / waiting_plan / no_path) for on_blocked.alarm_s -> voice
        every alarm_every_s; past pause_s a PAUSED_FAULT label. loc_suspect and the localization
        loss keep their own messages.
      * progress watchdog: the distance to the goal has not shrunk by progress_m within
        progress_s (and no blocked alarm is already talking): voice + PAUSED_FAULT. Catches a
        hold that keeps resetting the bridge's blocked timer (re-align turns between detours).
      * a new bridge session (the bridge restarted) re-sends the current goal instead of
        reading the lost goal as "replaced by someone else".
    """

    UNSEEN = "<unseen>"

    def __init__(self, route, params=None):
        self.route, self.p = route, params or PatrolParams()
        self.legs = route.legs()
        self.state, self.state_at = "WAIT_LOC", None
        self.i = 0
        # The first phase read is not an "entry": a node restarted while Hiking is already in
        # AUTO_NAV must not drive off on its own; the operator gives a fresh L1.
        self.phase = self.UNSEEN      # last KNOWN phase: an unreadable status never overwrites it
        self.phase_unknown_since = None
        self.rounds = 0
        self.bridge_session = None    # PacketEncoder session of the bridge we last heard
        self.rebind_pending = False   # the bridge restarted: GOTO gives its goal again
        self._reset_leg()
        self.blocked_label = False
        self.notes = {}           # say-once / rate-limit memory
        self.skipped = []

    # -- helpers
    def _reset_leg(self):
        self.sent, self.sent_at, self.bound_id, self.retries = None, None, None, 0
        self.no_route_since, self.detours_seen = None, None
        self.alarm_at, self.blocked_said = None, False
        self.dwell_until = None
        self.fault_since, self.fault_said, self.fault_label = None, False, False
        self.best_d, self.best_at, self.stall_label = None, None, False

    def _enter(self, state, now, out, **info):
        if state != self.state:
            ev = {"event": "state", "from": self.state, "to": state, "leg": self.i}
            ev.update(info)
            out.append(("event", ev))
        self.state, self.state_at = state, now

    def _say_once(self, key, text, out):
        if not self.notes.get(key):
            self.notes[key] = True
            out.append(("say", text))

    def _say_every(self, key, text, every_s, now, out):
        last = self.notes.get(key)
        if last is None or now - last >= every_s:
            self.notes[key] = now
            out.append(("say", text))

    def _leg_name(self):
        leg = self.legs[self.i]
        return "起点" if leg.name == "start" else "第%d点" % (self.i + 1)

    def _send_goal(self, now, out):
        leg = self.legs[self.i]
        self.sent, self.sent_at, self.bound_id = leg.goal(), now, None
        out.append(("goal", leg.goal()))
        out.append(("event", {"event": "goal", "leg": self.i, "name": leg.name,
                              "goal": [leg.x, leg.y, None if leg.yaw is None else math.degrees(leg.yaw)],
                              "retry": self.retries}))

    @staticmethod
    def _loc_suspect(bridge):
        # why can be masked by an earlier health reason (pose_stale); the flag is not.
        return bridge.get("loc_suspect") is True or bridge.get("why") == "loc_suspect"

    def _matches(self, goal):
        if self.sent is None or not goal or len(goal) < 2 or goal[0] is None:
            return False
        return abs(goal[0] - self.sent[0]) <= self.p.match_m and abs(goal[1] - self.sent[1]) <= self.p.match_m

    def _start_leg(self, now, out):
        self.rebind_pending = False    # a fresh goal goes out anyway
        self._reset_leg()
        self._enter("GOTO", now, out)
        self._send_goal(now, out)

    def _next_leg(self, now, out):
        self.i += 1
        if self.i >= len(self.legs):
            self.rounds += 1
            self._enter("DONE", now, out, rounds=self.rounds, skipped=list(self.skipped))
            out.append(("say", "巡检完成，已回到起点" if not self.skipped
                        else "巡检结束，有%d个点没有到达" % len(self.skipped)))
            return
        self._start_leg(now, out)

    # -- main entry
    def step(self, now, phase, bridge, bridge_age):
        """phase: Hiking phase or None; bridge: last /hiking_nav/state dict or None."""
        out = []
        known = phase is not None
        if known:
            # An entry needs a KNOWN non-AUTO_NAV phase before it (review 2026-11-30: one
            # stale status read used to make UNSEEN/AUTO_NAV -> None -> AUTO_NAV an "entry",
            # so a restarted node drove off, and GOTO cancelled + re-sent its goal).
            entered_auto = phase == "AUTO_NAV" and self.phase not in ("AUTO_NAV", self.UNSEEN)
            left_auto = self.phase == "AUTO_NAV" and phase != "AUTO_NAV"
            self.phase, self.phase_unknown_since = phase, None
        else:
            entered_auto = left_auto = False
            if self.phase_unknown_since is None:
                self.phase_unknown_since = now
        bridge_ok = bridge is not None and bridge_age is not None and bridge_age <= self.p.bridge_ttl_s
        loc_ok = bridge_ok and bridge.get("loc_ok") is True
        if bridge_ok and bridge.get("session") is not None:
            if self.bridge_session is not None and bridge["session"] != self.bridge_session:
                self.rebind_pending = True
                out.append(("event", {"event": "bridge_restarted", "from": self.bridge_session,
                                      "to": bridge["session"], "state": self.state}))
            self.bridge_session = bridge["session"]
        if not bridge_ok:
            self._say_once("bridge_down", "导航程序没有响应", out)
        else:
            self.notes.pop("bridge_down", None)

        if self.state in ("WAIT_LOC", "READY", "DONE"):
            if not loc_ok:
                if self.state != "WAIT_LOC":
                    self._enter("WAIT_LOC", now, out)
                self._say_every("loc_wait", "定位未就绪", self.p.loc_warn_every_s, now, out)
                if entered_auto:
                    out.append(("say", "定位未就绪，不能开始巡检"))
                return out
            self.notes.pop("loc_wait", None)
            if self.state == "WAIT_LOC":
                self._enter("READY", now, out)
                out.append(("say", "定位就绪，按L1开始巡检"))
            if entered_auto:   # only an AUTO_NAV entry seen here starts a patrol
                self.i, self.skipped = 0, []
                self.notes.pop("loc_lost", None)
                out.append(("say", "开始巡检，共%d个点" % len(self.route.waypoints)))
                self._start_leg(now, out)
            return out

        if self.state == "PAUSED":
            if entered_auto:
                out.append(("say", "继续巡检，前往" + self._leg_name()))
                self._start_leg(now, out)
            return out

        # GOTO / DWELL: the operator leaving AUTO_NAV pauses the mission.
        if left_auto or (known and phase != "AUTO_NAV"):
            out.append(("cancel",))
            self._enter("PAUSED", now, out, why=str(phase))
            out.append(("say", "巡检暂停"))
            return out
        if not known:
            # Keep the goal (Hiking ignores the bridge outside AUTO_NAV anyway) and advance nothing.
            if now - self.phase_unknown_since >= self.p.phase_unknown_pause_s:
                out.append(("cancel",))
                self._enter("PAUSED", now, out, why="phase_unknown")
                out.append(("say", "读不到运控状态，巡检暂停"))
            return out

        if self.rebind_pending and self.state == "GOTO":
            # The restarted bridge lost our goal (goal_id starts again at 0): give it again.
            # Before, this read as goal_replaced -> PAUSED while a latched goal kept it driving.
            self.bound_id, self.retries, self.rebind_pending = None, 0, False
            self._say_once("bridge_restart", "导航程序已重启，重新下发目标", out)
            self._send_goal(now, out)
            return out
        self.notes.pop("bridge_restart", None)

        if self.state == "DWELL":
            # Standing still is exactly when the 11-27 corridor pose slid: a loc_suspect latched
            # here must not be unlatched by the next leg's goal (review 2026-11-30).
            if bridge_ok and self._loc_suspect(bridge):
                self._say_once("loc_suspect", "定位可疑，原地等待，请接管后按L1继续", out)
                return out
            self.notes.pop("loc_suspect", None)
            if now >= self.dwell_until and bridge_ok:
                self._next_leg(now, out)
            return out

        # GOTO
        if not bridge_ok:
            return out
        if not loc_ok:
            self._say_once("loc_lost", "定位丢失，原地等待", out)
            return out
        if self.notes.pop("loc_lost", None):
            out.append(("say", "定位恢复"))
        nav = bridge.get("nav") or {}
        if self.bound_id is None:
            if self._matches(bridge.get("goal")):
                self.bound_id = nav.get("goal_id")
            elif now - self.sent_at >= self.p.goal_bind_s:
                if self.retries >= self.p.goal_retries:
                    out.append(("say", self._leg_name() + "目标没有被接受，跳过"))
                    self.skipped.append(self.legs[self.i].name)
                    self._next_leg(now, out)
                    return out
                self.retries += 1
                self._send_goal(now, out)
                return out
            else:
                return out
        if nav.get("goal_id") != self.bound_id or not self._matches(bridge.get("goal")):
            # someone else (the web page) replaced the goal: give way, pause the mission
            out.append(("event", {"event": "goal_replaced", "goal": bridge.get("goal")}))
            self._enter("PAUSED", now, out, why="goal_replaced")
            out.append(("say", "目标被外部修改，巡检暂停"))
            return out
        # Checked once the bridge works on OUR goal: right after a start/resume goal the state
        # may still carry the latch that this goal clears (no false "suspect" announcement).
        if self._loc_suspect(bridge):
            # Bridge latch: the map pose moved while it commanded zero. Only a new goal
            # unlatches it, i.e. the operator's takeover + L1 (this layer never re-sends).
            self._say_once("loc_suspect", "定位可疑，原地等待，请接管后按L1继续", out)
            return out
        self.notes.pop("loc_suspect", None)

        why = bridge.get("why") or ""
        if why == "arrived":
            leg = self.legs[self.i]
            out.append(("event", {"event": "arrived", "leg": self.i, "name": leg.name,
                                  "pose": bridge.get("pose")}))
            if leg.name == "start":
                self._next_leg(now, out)
                return out
            out.append(("say", "到达" + self._leg_name()))
            self._reset_leg()
            self.dwell_until = now + leg.dwell_s
            self._enter("DWELL", now, out)
            return out

        if nav.get("route_error") == "no_route":
            if self.no_route_since is None:
                self.no_route_since = now
            elif now - self.no_route_since >= self.route.no_route_skip_s:
                if self.legs[self.i].name == "start":
                    self._say_every("no_home", "无法规划回起点的路线，需要人工", self.route.pause_every_s, now, out)
                    return out
                out.append(("say", self._leg_name() + "无法到达，跳过"))
                self.skipped.append(self.legs[self.i].name)
                self._next_leg(now, out)
                return out
        else:
            self.no_route_since = None

        self._watchdogs(now, bridge, nav, out)

        detours = nav.get("detours")
        if detours is not None:
            if self.detours_seen is not None and detours > self.detours_seen:
                out.append(("say", "正在绕行"))
            self.detours_seen = detours

        blocked_s = nav.get("blocked_s")
        if blocked_s is None:
            if self.blocked_said:
                out.append(("say", "继续前进"))
            if self.blocked_label:
                out.append(("event", {"event": "unblocked", "leg": self.i}))
            self.blocked_said = self.blocked_label = False
            self.notes.pop("blocked", None)
            self.notes.pop("paused_blocked", None)
            return out
        if blocked_s >= self.route.pause_s:
            if not self.blocked_label:
                self.blocked_label = True
                out.append(("event", {"event": "paused_blocked", "leg": self.i, "blocked_s": blocked_s}))
            self.blocked_said = True
            self._say_every("paused_blocked", "通道被堵住，需要人工处理", self.route.pause_every_s, now, out)
        elif blocked_s >= self.route.alarm_s:
            self.blocked_said = True
            self._say_every("blocked", "前方有障碍，等待通行", self.route.alarm_every_s, now, out)
        return out

    # -- watchdogs (GOTO only, after binding; they never send or cancel anything)
    NO_PLAN = ("routing", "waiting_plan", "no_path")

    def _watchdogs(self, now, bridge, nav, out):
        why = bridge.get("why") or ""
        faulty = bridge.get("health") is False or why in self.NO_PLAN
        if faulty:
            if self.fault_since is None:
                self.fault_since = now
            held = now - self.fault_since
            if held >= self.route.pause_s:
                if not self.fault_label:
                    self.fault_label = True
                    out.append(("event", {"event": "paused_fault", "leg": self.i, "why": why,
                                          "held_s": round(held, 1)}))
                self.fault_said = True
                self._say_every("fault_pause", "导航异常，需要人工处理", self.route.pause_every_s, now, out)
            elif held >= self.route.alarm_s:
                if not self.fault_said:
                    out.append(("event", {"event": "fault_alarm", "leg": self.i, "why": why}))
                self.fault_said = True
                self._say_every("fault", "导航异常，原地等待", self.route.alarm_every_s, now, out)
        elif self.fault_since is not None:
            if self.fault_said:
                out.append(("say", "导航恢复"))
                out.append(("event", {"event": "fault_cleared", "leg": self.i}))
            self.fault_since, self.fault_said, self.fault_label = None, False, False
            self.notes.pop("fault", None)
            self.notes.pop("fault_pause", None)

        pose = bridge.get("pose")
        if not pose or len(pose) < 2 or pose[0] is None or self.sent is None:
            return
        d = math.hypot(pose[0] - self.sent[0], pose[1] - self.sent[1])
        if self.best_d is None or d < self.best_d - self.p.progress_m:
            if self.stall_label:
                out.append(("event", {"event": "progress_resumed", "leg": self.i}))
            self.best_d, self.best_at, self.stall_label = d, now, False
            self.notes.pop("stall", None)
            return
        blocked_s = nav.get("blocked_s")
        if faulty or self.fault_said or (blocked_s is not None and blocked_s >= self.route.alarm_s):
            # Another alarm owns this hold: the progress clock waits for it to end, so the robot
            # gets a full progress_s once it may move again (no announcement at the unblock).
            self.best_at = now
            return
        if now - self.best_at >= self.p.progress_s:
            if not self.stall_label:
                self.stall_label = True
                out.append(("event", {"event": "no_progress", "leg": self.i, "dist_m": round(d, 2),
                                      "since_s": round(now - self.best_at, 1), "why": why}))
            self._say_every("stall", "长时间没有进展，需要人工检查", self.route.alarm_every_s, now, out)

    def status(self):
        if self.state == "GOTO" and (self.fault_label or self.stall_label):
            state = "PAUSED_FAULT"
        elif self.state == "GOTO" and self.blocked_label:
            state = "PAUSED_BLOCKED"
        else:
            state = self.state
        return {"state": state,
                "leg": self.i, "legs": len(self.legs),
                "name": self.legs[self.i].name if self.i < len(self.legs) else None,
                "phase": None if self.phase == self.UNSEEN else self.phase, "rounds": self.rounds, "skipped": list(self.skipped),
                "bound_goal_id": self.bound_id}
