#!/usr/bin/env python3
"""ROS1 (Noetic) bridge: WK localization/planning -> Hiking author on PC2.

Runs next to the WK stack (FAST-LIO2 localizer + move_base). It never talks to
motors, LocoClient or /lowcmd. It sends one JSON datagram every 50 ms to the
Hiking author on 127.0.0.1:<udp_port>; the author only uses it in AUTO_NAV
(L1 in Hiking with neutral sticks) and treats anything stale as zero speed.

Modes:
  path    (default) goal on /hiking_nav/goal -> Navigator:
          route = direct, or over the stairs/steps in ~passages_file (static-map
          planner /static_planner/make_plan decides); each plan leg follows
          /move_base/make_plan at 1 Hz (turn in place -> straight 0.5 -> settle),
          and a passage is crossed straight with no turning.
          Obstacles: zero-speed hold; a detour only after detour_wait_s blocked
          and within detour_max_dev_m of the static nominal path.
          Do NOT send the goal to move_base itself.
  cmd_vel goal to move_base as usual (/move_base_simple/goal); TEB /cmd_vel is
          reshaped by CmdVelShaper. For comparison only.

~send defaults to false (shadow): everything is computed and logged, nothing
is sent. Start with _send:=true only for the hoist / powered tests.

loc_suspect (HealthMonitor): the map pose moved > 0.3 m / 10 deg while every
command sent for 2 s was zero (or not adopted: health false, shadow mode) ->
health false, why=loc_suspect, latched. A new goal on /hiking_nav/goal or an
Empty on /hiking_nav/loc_reset unlatches it. In shadow mode, walking the robot
by hand latches it too (expected); send a goal or loc_reset afterwards.
With NO goal the latch does not make health false (why=loc_suspect_idle, zero
speed): Hiking only enters AUTO_NAV on a healthy stream, and that L1 is the
operator's acknowledgement (the patrol's next goal unlatches). The anchor is
taken only once localized for 1 s, so the boot relocalization never latches.
The state record carries the encoder session: a new one = the bridge restarted.
"""
import json
import math
import os
import socket
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from nav_msgs.srv import GetPlan, GetPlanRequest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String

from hiking_nav_core import (Clear, Clearance, CmdVelShaper, FollowerParams, HealthMonitor,
                             IcpTracker, Navigator, NavParams, PacketEncoder, load_passages,
                             path_in_robot, plan_route, wrap)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Bridge(object):
    def __init__(self):
        g = rospy.get_param
        self.mode = g("~mode", "path")
        if self.mode not in ("path", "cmd_vel"):
            raise ValueError("~mode must be path or cmd_vel")
        self.send = bool(g("~send", False))
        self.port = int(g("~udp_port", 47321))
        self.rate_hz = float(g("~rate", 20.0))
        self.map_frame = g("~map_frame", "map")
        self.base_frame = g("~base_frame", "base_link")
        self.heading_offset = math.radians(float(g("~heading_offset_deg", 0.0)))
        self.plan_service = g("~plan_service", "/move_base/make_plan")
        self.replan_period = float(g("~replan_period", 1.0))
        self.plan_tolerance = float(g("~plan_tolerance", 0.2))
        self.static_plan_service = g("~static_plan_service", "/static_planner/make_plan")
        # global_planner's standalone `planner` node serves navfn/MakeNavPlan;
        # check on PC2 with: rosservice type /static_planner/make_plan
        self.static_plan_type = g("~static_plan_type", "navfn")
        if self.static_plan_type not in ("navfn", "getplan"):
            raise ValueError("~static_plan_type must be navfn or getplan")
        # Costmaps drop robot-pose updates when TF is older than their
        # transform_tolerance (0.5 s); with an unsynced lidar they would plan on
        # an empty grid. Never move then.
        self.max_clock_offset = float(g("~max_clock_offset_s", 0.5))
        self.reloc_service = g("~reloc_check_service", "/slam_reloc_check")
        # icp  (default): /localizer/icp_status from wk_ws/patches/0002, a success within 3 s
        # reloc: WK's /slam_reloc_check only (latched after the first relocalization!)
        # none : no localization check (bench only)
        self.loc_check = g("~localization_check", "icp")
        if self.loc_check not in ("icp", "reloc", "none"):
            raise ValueError("~localization_check must be icp, reloc or none")
        log_dir = os.path.expanduser(g("~log_dir", "~/wk_hiking_bridge_logs"))
        passages_file = g("~passages_file", "")
        passages = []
        if passages_file:
            import yaml
            with open(os.path.expanduser(passages_file)) as fh:
                passages = load_passages(yaml.safe_load(fh))   # a bad file stops startup

        self.nav = Navigator(passages, FollowerParams(**g("~follower", {})), NavParams(**g("~nav", {})))
        self.shaper = CmdVelShaper()
        self.clearance = Clearance(**g("~clearance", {}))
        self.health = HealthMonitor(**g("~health", {}))
        self.icp = IcpTracker(float(g("~icp_ttl", 3.0)))
        self.encoder = PacketEncoder()

        self.lock = threading.Lock()
        self.plan_error = None
        self.last_offer = None
        self.scan_points, self.scan_at, self.scan_frame = [], None, None
        self.high_points, self.high_at = [], None
        self.filter_status = None          # last /obstacle_filter/status (None: plain scan)
        self.filter_status_at = None
        self._scan_logged_at, self._scan_logged_block = None, False
        self.cmd_vel, self.cmd_vel_at = (0.0, 0.0), None
        self.reloc_ok, self.reloc_at = None, None
        self.clock_offset = None
        self.loc_reset_req = None          # "goal" / "manual": unlatch loc_suspect next tick
        self._loc_suspects_logged = 0

        self.tf_buffer = tf2_ros.Buffer(rospy.Duration(5.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.target = ("127.0.0.1", self.port)

        os.makedirs(log_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%dT%H%M%S")
        self.log_path = os.path.join(log_dir, "bridge_%s_%s.jsonl" % (stamp, self.encoder.session))
        self.log = open(self.log_path, "a", buffering=1)
        self._write({"event": "start", "mode": self.mode, "send": self.send, "port": self.port,
                     "session": self.encoder.session, "map_frame": self.map_frame,
                     "base_frame": self.base_frame, "heading_offset_deg": math.degrees(self.heading_offset),
                     "localization_check": self.loc_check, "passages_file": passages_file,
                     "passages": [vars(p) for p in passages], "nav": vars(self.nav.p),
                     "follower": vars(self.nav.follower.p), "clearance": vars(self.clearance)})

        self.state_pub = rospy.Publisher("/hiking_nav/state", String, queue_size=5)
        self.path_pub = rospy.Publisher("/hiking_nav/plan", Path, queue_size=1, latch=True)
        rospy.Subscriber("/hiking_nav/goal", PoseStamped, self._on_goal, queue_size=1)
        rospy.Subscriber("/hiking_nav/cancel", Empty, self._on_cancel, queue_size=1)
        # Unlatch loc_suspect without a new goal (after checking / relocalizing by hand).
        rospy.Subscriber("/hiking_nav/loc_reset", Empty, self._on_loc_reset, queue_size=1)
        rospy.Subscriber(g("~scan_topic", "/scan"), LaserScan, self._on_scan, queue_size=1)
        # High band (about 0.85..1.35 m above the feet): people, not risers. Used on
        # the line to a passage entry and inside the passage.
        rospy.Subscriber(g("~scan_high_topic", "/scan_high"), LaserScan,
                         lambda m: self._on_scan(m, high=True), queue_size=1)
        rospy.Subscriber("/obstacle_filter/status", String, self._on_filter_status, queue_size=1)
        if self.loc_check == "icp":
            rospy.Subscriber(g("~icp_topic", "/localizer/icp_status"), String, self._on_icp, queue_size=5)
        if self.mode == "cmd_vel":
            rospy.Subscriber(g("~cmd_vel_topic", "/cmd_vel"), Twist, self._on_cmd_vel, queue_size=1)
        else:
            threading.Thread(target=self._planner_loop, name="planner", daemon=True).start()
        if self.loc_check in ("icp", "reloc"):   # reloc state is logged in icp mode too
            threading.Thread(target=self._reloc_loop, name="reloc", daemon=True).start()
        rospy.loginfo("wk_hiking_bridge mode=%s send=%s port=%d log=%s",
                      self.mode, self.send, self.port, self.log_path)

    # -- inputs ----------------------------------------------------------
    def _write(self, record):
        record.setdefault("t", time.monotonic())
        try:
            self.log.write(json.dumps(record, allow_nan=False, default=str) + "\n")
        except (ValueError, OSError):
            pass

    def _on_goal(self, msg):
        if msg.header.frame_id not in ("", self.map_frame):
            rospy.logwarn("goal frame %s ignored (need %s)", msg.header.frame_id, self.map_frame)
            return
        yaw = yaw_of(msg.pose.orientation)
        q = msg.pose.orientation
        has_yaw = abs(q.x) + abs(q.y) + abs(q.z) + abs(q.w) > 1e-6
        goal = (msg.pose.position.x, msg.pose.position.y, yaw if has_yaw else None)
        if not all(math.isfinite(v) for v in goal if v is not None):
            rospy.logwarn("non-finite goal ignored")
            return
        with self.lock:
            refused = self.nav.set_goal(goal)
            goal_id = self.nav.goal_id
            if not refused:
                self.loc_reset_req = "goal"     # a new goal unlatches loc_suspect
        if refused:
            rospy.logwarn("goal refused: %s", refused)
        self._write({"event": "goal", "goal": goal, "goal_id": goal_id, "refused": refused})

    def _on_cancel(self, _msg):
        with self.lock:
            self.nav.cancel()
        self._write({"event": "cancel"})

    def _on_loc_reset(self, _msg):
        with self.lock:
            self.loc_reset_req = "manual"

    def _on_icp(self, msg):
        with self.lock:
            self.icp.on_status(time.monotonic(), msg.data)

    def _on_filter_status(self, msg):
        try:
            self.filter_status, self.filter_status_at = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def floor_age(self, now):
        """Age of the filter's floor fit. None without a live filter: then /scan is either the
        plain band (no floor needed) or stale, which the health check sees by itself."""
        if self.filter_status_at is None or now - self.filter_status_at > 3.0:
            return None
        return self.filter_status.get("floor_age_s")

    def _log_scan(self, now, points, scan_at, pose, why, blocked, active):
        """What the avoidance saw: 2 Hz with a goal, every 5 s without, and at once when a
        block starts. Points within 3 m in the robot frame, centimetres: [x0, y0, x1, y1, ...]."""
        started = blocked and not self._scan_logged_block
        self._scan_logged_block = blocked
        period = 0.5 if active else 5.0
        if scan_at is None or (not started and self._scan_logged_at is not None
                               and now - self._scan_logged_at < period):
            return
        self._scan_logged_at = now
        cm = [int(round(100.0 * v)) for x, y in points if x * x + y * y <= 9.0 for v in (x, y)]
        self._write({"event": "scan", "tick": self.encoder.seq, "why": why, "pose": pose,
                     "scan_age": now - scan_at, "filter": self.filter_status, "xy_cm": cm})

    def _on_scan(self, msg, high=False):
        pts = []
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min <= r <= min(msg.range_max, 5.0):
                pts.append((r * math.cos(a), r * math.sin(a)))
            a += msg.angle_increment
        frame = msg.header.frame_id
        if frame and frame != self.base_frame:
            try:
                tr = self.tf_buffer.lookup_transform(self.base_frame, frame, rospy.Time(0))
                tx, ty = tr.transform.translation.x, tr.transform.translation.y
                yaw = yaw_of(tr.transform.rotation)
                c, s = math.cos(yaw), math.sin(yaw)
                pts = [(tx + c * x - s * y, ty + s * x + c * y) for x, y in pts]
            except tf2_ros.TransformException:
                return  # scan goes stale -> health false
        if self.heading_offset:
            # Same "forward" as pose(): base_link x rotated by heading_offset.
            c, s = math.cos(-self.heading_offset), math.sin(-self.heading_offset)
            pts = [(c * x - s * y, s * x + c * y) for x, y in pts]
        with self.lock:
            if high:
                self.high_points, self.high_at = pts, time.monotonic()
            else:
                self.scan_points, self.scan_at, self.scan_frame = pts, time.monotonic(), frame

    def _on_cmd_vel(self, msg):
        with self.lock:
            self.cmd_vel, self.cmd_vel_at = (msg.linear.x, msg.angular.z), time.monotonic()

    def pose(self):
        """(x, y, yaw) of base_frame in map_frame and its age in seconds.

        FAST-LIO stamps TF with lidar time, which need not match the PC2 clock
        (MID-360 without PTP). Freshness is therefore 'how long since the TF
        stamp last advanced', measured on this machine's monotonic clock.
        """
        try:
            tr = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, rospy.Time(0))
        except tf2_ros.TransformException:
            return None, None
        now = time.monotonic()
        stamp = tr.header.stamp.to_nsec()
        if stamp != getattr(self, "_tf_stamp", None):
            self._tf_stamp, self._tf_changed_at = stamp, now
            # PC2 clock minus TF (lidar) clock. Large = MID-360 not time-synced:
            # the bridge still works, but move_base's obstacle layer may not.
            offset = rospy.Time.now().to_sec() - tr.header.stamp.to_sec()
            if self.clock_offset is None or abs(offset - self.clock_offset) > 0.5:
                self._write({"event": "clock_offset", "pc2_minus_tf_s": offset})
                if abs(offset) > 0.5:
                    rospy.logwarn("TF stamps differ from the PC2 clock by %.3f s", offset)
            self.clock_offset = offset
        age = now - self._tf_changed_at
        t = tr.transform
        return (t.translation.x, t.translation.y,
                wrap(yaw_of(t.rotation) + self.heading_offset)), age

    def _make_plan(self, proxy, start, target, yaw, kind="getplan"):
        if kind == "navfn":
            from navfn.srv import MakeNavPlanRequest
            req = MakeNavPlanRequest()
        else:
            req = GetPlanRequest()
        for stamped, (x, y, a) in ((req.start, start), (req.goal, (target[0], target[1], yaw or 0.0))):
            stamped.header.frame_id = self.map_frame
            stamped.header.stamp = rospy.Time.now()
            stamped.pose.position.x, stamped.pose.position.y = x, y
            stamped.pose.orientation.z, stamped.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        if kind == "navfn":
            resp = proxy(req)
            poses = list(resp.path) if resp.plan_found else []
        else:
            req.tolerance = self.plan_tolerance
            poses = list(proxy(req).plan.poses)
        return [(p.pose.position.x, p.pose.position.y) for p in poses], poses

    def _proxy(self, name, kind="getplan"):
        cache = self.__dict__.setdefault("_proxies", {})
        if name not in cache:
            rospy.wait_for_service(name, timeout=2.0)
            if kind == "navfn":
                from navfn.srv import MakeNavPlan
                cache[name] = rospy.ServiceProxy(name, MakeNavPlan)
            else:
                cache[name] = rospy.ServiceProxy(name, GetPlan)
        return cache[name]

    def _static_plan(self, start, target, yaw):
        return self._make_plan(self._proxy(self.static_plan_service, self.static_plan_type),
                               start, target, yaw, self.static_plan_type)

    def _drop_proxy(self, name):
        self.__dict__.setdefault("_proxies", {}).pop(name, None)

    def _route(self, goal_id, goal, pose):
        """Static-map routing: direct, or over the registered passages."""
        lengths = {}

        def plan_len(a, b):
            key = (round(a[0], 2), round(a[1], 2), round(b[0], 2), round(b[1], 2))
            if key not in lengths:
                pts, _ = self._static_plan((a[0], a[1], 0.0), b, None)
                lengths[key] = (None if not pts else
                                sum(math.hypot(q[0] - p[0], q[1] - p[1]) for p, q in zip(pts, pts[1:])))
            return lengths[key]
        route = plan_route(pose[:2], goal[:2], self.nav.passages, plan_len)
        with self.lock:
            self.nav.set_route(goal_id, route, time.monotonic())
        self._write({"event": "route", "goal_id": goal_id, "plans": len(lengths),
                     "route": None if route is None else [(p.name, e) for p, e in route]})

    def _thread_error(self, where, exc):
        """A background thread hit an unexpected error: log it and keep going.

        Without this an ImportError (navfn not installed), a bad service reply
        or a bug would end the thread silently; the robot would then hold zero
        for good (path_stale / not_localized) with nothing in the log saying why.
        """
        count = self.__dict__.setdefault("_thread_errors", {})
        count[where] = count.get(where, 0) + 1
        self._write({"event": "thread_error", "thread": where, "count": count[where],
                     "error": "%s: %s" % (type(exc).__name__, exc)})
        rospy.logerr_throttle(5.0, "%s thread error #%d: %s: %s"
                              % (where, count[where], type(exc).__name__, exc))

    def _planner_loop(self):
        while not rospy.is_shutdown():
            time.sleep(self.replan_period)
            try:
                self._planner_cycle()
            except Exception as exc:   # never let the planner thread die
                self.__dict__.setdefault("_proxies", {}).clear()
                self.plan_error = "planner_exception:" + type(exc).__name__
                self._thread_error("planner", exc)

    def _planner_cycle(self):
        pose, _age = self.pose()
        if pose is None:
            self.plan_error = "no_pose"
            return
        with self.lock:
            route_req = self.nav.route_request(time.monotonic())
            plan_req = self.nav.plan_request()
        service = self.static_plan_service
        try:
            if route_req is not None:
                self._route(route_req[0], route_req[1], pose)
                return
            if plan_req is None:
                return
            goal_id, idx, target, yaw, need_nominal = plan_req
            if need_nominal:
                nominal, _ = self._static_plan(pose, target, yaw)
                with self.lock:
                    self.nav.offer_nominal(goal_id, idx, nominal)
            service = self.plan_service
            pts, poses = self._make_plan(self._proxy(service), pose, target, yaw)
            with self.lock:
                self.last_offer = self.nav.offer_path(goal_id, idx, pts, time.monotonic())
            self.plan_error = None if pts else "empty_plan"
            if pts:
                out = Path()
                out.header.frame_id = self.map_frame
                out.header.stamp = rospy.Time.now()
                out.poses = poses
                self.path_pub.publish(out)
        except (rospy.ROSException, rospy.ServiceException) as exc:
            self._drop_proxy(service)
            self.plan_error = service + ":" + type(exc).__name__

    def _reloc_loop(self):
        try:
            from fastlio.srv import SlamRelocCheck
        except ImportError as exc:
            rospy.logerr("fastlio.srv.SlamRelocCheck not importable: source the WK devel space")
            self._thread_error("reloc", exc)
            return  # reloc_ok stays None -> not_localized (reloc mode); logged in icp mode
        proxy = None
        while not rospy.is_shutdown():
            try:
                if proxy is None:
                    rospy.wait_for_service(self.reloc_service, timeout=2.0)
                    proxy = rospy.ServiceProxy(self.reloc_service, SlamRelocCheck)
                ok = bool(proxy().status)
                with self.lock:
                    self.reloc_ok, self.reloc_at = ok, time.monotonic()
            except (rospy.ROSException, rospy.ServiceException):
                proxy = None
            except Exception as exc:   # never let the reloc thread die
                proxy = None
                self._thread_error("reloc", exc)
            time.sleep(1.0)

    # -- one cycle -------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        with self.lock:
            loc_reset, self.loc_reset_req = self.loc_reset_req, None
        if loc_reset is not None:
            was = self.health.loc_suspect
            self.health.reset_loc_suspect(now)
            if was is not None:
                self._write({"event": "loc_suspect_reset", "by": loc_reset, "was": was})
        pose, pose_age = self.pose()
        with self.lock:
            icp_ok, icp_age = self.icp.state(now)
            reloc_ok, reloc_at = self.reloc_ok, self.reloc_at
        if self.loc_check == "icp":
            loc_ok, loc_age = icp_ok, icp_age
        elif self.loc_check == "reloc":
            loc_ok, loc_age = reloc_ok, (None if reloc_at is None else now - reloc_at)
        else:
            loc_ok, loc_age = True, 0.0
        if pose is not None:
            self.health.pose_sample(now, pose, localized=self.health.localized(loc_ok, loc_age))
        if self.health.loc_suspects != self._loc_suspects_logged:
            self._loc_suspects_logged = self.health.loc_suspects
            self._write(dict({"event": "loc_suspect"}, **self.health.loc_suspect))
            rospy.logwarn("loc_suspect: map pose moved %.2f m / %.1f deg while every command was zero",
                          self.health.loc_suspect["moved_m"], self.health.loc_suspect["turned_deg"])
        with self.lock:
            points, scan_at = self.scan_points, self.scan_at
            high_points, high_at = self.high_points, self.high_at
            cmd_vel, cmd_vel_at = self.cmd_vel, self.cmd_vel_at
            icp_last = self.icp.last
            # Without a goal nothing is driven: a latched loc_suspect must not block AUTO_NAV entry.
            goal_active = self.mode != "path" or self.nav.goal is not None
            need_path = self.mode == "path" and self.nav.needs_path()
            path_age = self.nav.path_age(now)
            need_high = self.mode == "path" and self.nav.needs_scan_high()
            high_half_width = self.nav.clear_half_width()
            fwd_path = self.nav.forward_path() if self.mode == "path" else None
        path_ahead = ([] if fwd_path is None or pose is None else
                      path_in_robot(pose, fwd_path, self.clearance.forward_far_m + 0.5))
        fwd_clear, turn_clear, nearest = self.clearance.evaluate(points, path_ahead=path_ahead)
        fwd_block = self.clearance.block
        fwd_high, _t, nearest_high = self.clearance.evaluate(high_points, high_half_width)
        bad = self.health.check(now, pose_age, None if scan_at is None else now - scan_at,
                                path_age, loc_ok, loc_age, need_path=need_path, goal_active=goal_active,
                                floor_age=self.floor_age(now) if need_path or self.mode == "cmd_vel" else None)
        if bad is None and need_high and (high_at is None or now - high_at > self.health.scan_ttl):
            bad = "scan_high_stale"
        if (bad is None and self.mode == "path" and self.clock_offset is not None
                and abs(self.clock_offset) > self.max_clock_offset):
            bad = "tf_clock_offset"
        if self.mode == "cmd_vel" and bad is None and (cmd_vel_at is None or now - cmd_vel_at > 0.3):
            bad = "cmd_vel_stale"

        vx = wz = 0.0
        why = bad or "idle"
        with self.lock:
            if bad is None:
                if self.mode == "path":
                    vx, wz, why = self.nav.step(now, pose, Clear(fwd_clear, turn_clear, fwd_high))
                else:
                    vx, wz, why = self.shaper.step(now, cmd_vel[0], cmd_vel[1], fwd_clear, turn_clear)
                if self.health.loc_suspect is not None and not (vx or wz):
                    why = "loc_suspect_idle"   # healthy zero: L1 may enter AUTO_NAV, nothing drives
            else:
                # Restart the motion sequence from SETTLE once healthy again.
                self.nav.interrupt(now)
            nav_status = self.nav.status(now)
            follower = self.nav.follower
            state, final, err = follower.state, follower.final, follower.last_error
            turns, straights = follower.turns, follower.straights
            path_len, goal = len(self.nav.path), self.nav.goal
        healthy = bad is None
        packet = self.encoder.encode(vx, wz, healthy, why)
        sent = False
        if self.send:
            try:
                self.sock.sendto(packet, self.target)
                sent = True
            except OSError:
                pass
        # Hiking can only be moving on our account if this packet went out healthy.
        self.health.command_sample(now, vx, wz, adopted=healthy and sent)
        still = self.health.still_moved
        record = {"seq": self.encoder.seq, "session": self.encoder.session, "pose": pose, "pose_age": pose_age, "vx": vx, "wz": wz,
                  "health": healthy, "why": why, "sent": sent, "state": state, "final": final,
                  "err_deg": None if err is None else math.degrees(err),
                  "fwd_clear": fwd_clear, "fwd_block": fwd_block, "turn_clear": turn_clear, "fwd_high": fwd_high,
                  "nearest_m": nearest, "nearest_high_m": nearest_high,
                  "goal": goal, "path_len": path_len, "plan_error": self.plan_error,
                  "offer": self.last_offer, "nav": nav_status,
                  "loc_ok": loc_ok, "icp": icp_last, "reloc_ok": reloc_ok,
                  "loc_suspect": self.health.loc_suspect is not None,
                  "loc_suspect_info": self.health.loc_suspect,
                  "still_moved": None if still is None else [round(still[0], 3), round(still[1], 1)],
                  "clock_offset_s": self.clock_offset, "jumps": self.health.jumps,
                  "turns": turns, "straights": straights}
        self._write(record)
        self._log_scan(now, points, scan_at, pose, why, not (fwd_clear and turn_clear), goal is not None)
        self.state_pub.publish(String(data=json.dumps(record, allow_nan=False, default=str)))

    def _send_unhealthy(self, why):
        if not self.send:
            return
        try:
            self.sock.sendto(self.encoder.encode(0.0, 0.0, False, why), self.target)
        except (OSError, ValueError):
            pass

    def run(self):
        period = 1.0 / self.rate_hz
        next_t = time.monotonic()
        while not rospy.is_shutdown():
            try:
                self.tick()
            except Exception as exc:
                # A bug in one cycle must not end the node silently: say
                # health=false (the author holds zero) and try the next cycle.
                self._thread_error("tick", exc)
                self._send_unhealthy("bridge_exception")
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.monotonic()
        self._write({"event": "stop"})


if __name__ == "__main__":
    rospy.init_node("wk_hiking_bridge")
    Bridge().run()
