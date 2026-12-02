#!/usr/bin/env python3
"""ROS1 (Noetic) patrol node on PC2: frozen map bundle -> goals for wk_hiking_bridge.

    run_patrol.sh                       # bundle ~/wk_maps/active (a symlink to a frozen bundle)
    run_patrol.sh _bundle:=$HOME/wk_maps/my_room

It never sends velocities and never talks to Hiking. It
  - refuses a bundle whose MANIFEST.sha256 does not match (tools/route_lint.py --freeze);
  - seeds WK relocalization with the bundle's map_body_seed.json, only while the robot has not
    left the start mark in this boot (patrol_core.WalkTracker: FAST-LIO odometry before the
    relocalization, distance from the start mark after it; remembered per boot in a marker
    file under ~walked_marker_dir, default /run/user/<uid>, so a restarted node knows too);
  - reads the Hiking supervisor's status.json (2 Hz, atomic) for the phase, read only;
  - on an AUTO_NAV entry it sees (operator L1) publishes /hiking_nav/goal leg by leg,
    cancels on AUTO_NAV exit, resumes the current leg on the next entry;
  - speaks through the voice relay (tools/voice_udp.py, UDP 127.0.0.1:47910) and logs JSONL.
The bridge keeps every safety decision: stop zone, <=1 m detour, health -> zero speed.
"""
import json
import os
import socket
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, String
from tf.transformations import euler_from_quaternion, quaternion_from_euler

from patrol_core import (PatrolParams, PatrolRunner, RouteError, WalkTracker, bundle_id,
                         latest_status_file, load_route, read_hiking_phase, verify_manifest)


class Voice(object):
    """Fire-and-forget UDP to the voice relay; the text is always logged too."""

    def __init__(self, port, log):
        self.target, self.log = ("127.0.0.1", int(port)), log
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def say(self, text):
        self.log({"event": "say", "text": text})
        rospy.loginfo("say: %s", text)
        try:
            self.sock.sendto(text.encode("utf-8")[:480], self.target)
        except OSError:
            pass


def boot_id():
    try:
        with open("/proc/sys/kernel/random/boot_id") as fh:
            return fh.read().strip().replace("-", "")[:16] or "unknown"
    except OSError:
        return "unknown"


class Node(object):
    def __init__(self):
        g = rospy.get_param
        self.bundle = os.path.realpath(os.path.expanduser(g("~bundle", "~/wk_maps/active")))
        self.runs_dir = os.path.expanduser(g("~runs_dir", os.environ.get("G1_HIKING_RUNS", "~/g1_hiking/runs")))
        self.rate_hz = float(g("~rate_hz", 10.0))
        self.seed_reloc = bool(g("~seed_reloc", True))
        self.reloc_every_s = float(g("~reloc_every_s", 10.0))
        self.reloc_max = int(g("~reloc_max", 6))
        log_dir = os.path.expanduser(g("~log_dir", "~/patrol_logs"))
        os.makedirs(log_dir, exist_ok=True)
        self.log_file = open(os.path.join(log_dir, "patrol_%s.jsonl" % time.strftime("%Y%m%dT%H%M%S")),
                             "a", buffering=1)
        self.voice = Voice(g("~voice_port", 47910), self._write)

        self.lock = threading.Lock()
        self.bridge, self.bridge_at = None, None
        self.reloc_tries, self.reloc_last = 0, None

        problems = verify_manifest(self.bundle) if g("~require_frozen", True) else []
        self.runner = None
        try:
            if problems:
                raise RouteError("; ".join(problems))
            route = load_route(os.path.join(self.bundle, "route.yaml"))
            self.runner = PatrolRunner(route, PatrolParams(**g("~patrol", {})))
        except (RouteError, ValueError, OSError) as exc:
            self.error = str(exc)
        else:
            self.error = None
        marker_dir = os.path.expanduser(g("~walked_marker_dir", "/run/user/%d" % os.getuid()))
        self.walk = WalkTracker(None if self.runner is None else self.runner.route.start,
                                marker=os.path.join(marker_dir, "g1_patrol_walked_%s" % boot_id()))
        self._write({"event": "start", "bundle": self.bundle, "bundle_id": bundle_id(self.bundle),
                     "runs_dir": self.runs_dir, "error": self.error,
                     "walked_marker": self.walk.marker, "walked": self.walk.why,
                     "waypoints": None if self.runner is None else
                     [[w.name, w.x, w.y] for w in self.runner.route.waypoints]})

        # Not latched (second review 2026-11-30): a latched goal was re-delivered to a restarted
        # bridge, which then drove an old leg while this node had paused. The runner re-sends
        # until the bridge echoes the goal (goal_bind_s x goal_retries) and after a bridge restart.
        self.goal_pub = rospy.Publisher("/hiking_nav/goal", PoseStamped, queue_size=1, latch=False)
        self.cancel_pub = rospy.Publisher("/hiking_nav/cancel", Empty, queue_size=1)
        self.state_pub = rospy.Publisher("/hiking_patrol/state", String, queue_size=2)
        rospy.Subscriber("/hiking_nav/state", String, self._on_bridge, queue_size=1)
        if self.error:
            rospy.logerr("patrol disabled: %s", self.error)
            self.voice.say("巡检地图校验失败，只能手动行走")

    def _write(self, rec):
        rec.setdefault("t", round(time.monotonic(), 3))
        rec.setdefault("wall", time.strftime("%Y-%m-%dT%H:%M:%S"))
        try:
            self.log_file.write(json.dumps(rec, allow_nan=False, default=str, ensure_ascii=False) + "\n")
        except (ValueError, OSError):
            pass

    def _on_bridge(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.bridge, self.bridge_at = data, time.monotonic()

    # -- relocalization with the bundle seed (start mark only)
    def _maybe_reloc(self, now, bridge_ok, loc_ok, phase):
        if not self.seed_reloc or loc_ok or not bridge_ok:
            return
        if self.walk.walked:
            # Also with no attempt made yet (an early L1 + walk before WK was up): say it once.
            if not getattr(self, "_reloc_gave_up", False):
                self._reloc_gave_up = True
                self.voice.say("定位失败，机器人已离开起点，请放回起点后重启机器人")
            return
        if self.reloc_tries >= self.reloc_max or (self.reloc_last is not None and
                                                  now - self.reloc_last < self.reloc_every_s):
            return
        self.reloc_tries += 1
        self.reloc_last = now
        threading.Thread(target=self._reloc, args=(self.reloc_tries,), daemon=True).start()

    def _reloc(self, attempt):
        try:
            from fastlio.srv import SlamReLoc
            pose = json.load(open(os.path.join(self.bundle, "map_body_seed.json")))
            p, q = pose["position"], pose["quaternion"]
            if not rospy.get_param("/localizer/exact_map_body_seed", False):
                raise RuntimeError("WK not started with exact_map_body_seed:=true")
            rospy.wait_for_service("/slam_reloc", timeout=10)
            reply = rospy.ServiceProxy("/slam_reloc", SlamReLoc)(
                os.path.join(self.bundle, "map.pcd"), *(list(p) + list(euler_from_quaternion(q))))
            self._write({"event": "reloc", "attempt": attempt, "status": getattr(reply, "status", None)})
        except Exception as exc:   # never let a reloc failure kill the node
            self._write({"event": "reloc", "attempt": attempt, "error": "%s: %s" % (type(exc).__name__, exc)})
        if attempt == self.reloc_max:
            self.voice.say("自动定位多次失败，请检查起点位置")

    # -- loop
    def _publish_goal(self, goal):
        x, y, yaw = goal
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        msg.pose.position.x, msg.pose.position.y = x, y
        if yaw is not None:
            q = quaternion_from_euler(0.0, 0.0, yaw)
            msg.pose.orientation.x, msg.pose.orientation.y = q[0], q[1]
            msg.pose.orientation.z, msg.pose.orientation.w = q[2], q[3]
        self.goal_pub.publish(msg)

    def tick(self, now, last_log):
        path = latest_status_file(self.runs_dir)
        phase, phase_why = read_hiking_phase(path, now)
        with self.lock:
            bridge, bridge_at = self.bridge, self.bridge_at
        age = None if bridge_at is None else now - bridge_at
        bridge_ok = bridge is not None and age is not None and age <= 1.0
        if self.walk.update(now, phase, bridge_ok, bridge):
            self._write({"event": "walked", "why": self.walk.why, "pose": None if bridge is None else bridge.get("pose")})
        self._maybe_reloc(now, bridge_ok, bridge_ok and bridge.get("loc_ok") is True, phase)
        actions = [] if self.runner is None else self.runner.step(now, phase, bridge, age)
        for act in actions:
            if act[0] == "goal":
                if self.walk.mark("patrol_goal"):
                    self._write({"event": "walked", "why": "patrol_goal"})
                self._publish_goal(act[1])
            elif act[0] == "cancel":
                self.cancel_pub.publish(Empty())
                self._write({"event": "cancel"})
            elif act[0] == "say":
                self.voice.say(act[1])
            elif act[0] == "event":
                self._write(dict(act[1]))
        status = {"patrol": None if self.runner is None else self.runner.status(), "error": self.error,
                  "phase": phase, "phase_why": phase_why, "bridge_age": None if age is None else round(age, 2),
                  "loc_ok": None if bridge is None else bridge.get("loc_ok"),
                  "why": None if bridge is None else bridge.get("why"),
                  "pose": None if bridge is None else bridge.get("pose"),
                  "walked": self.walk.why, "reloc_tries": self.reloc_tries}
        self.state_pub.publish(String(data=json.dumps(status, default=str)))
        if now - last_log >= 0.5:
            status["event"] = "status"
            self._write(status)
            return now
        return last_log

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        last_log = 0.0
        while not rospy.is_shutdown():
            try:
                last_log = self.tick(time.monotonic(), last_log)
            except Exception as exc:   # log and keep going; the bridge holds zero on its own
                self._write({"event": "tick_error", "error": "%s: %s" % (type(exc).__name__, exc)})
                rospy.logerr("patrol tick error: %s", exc)
            rate.sleep()
        self._write({"event": "stop"})


if __name__ == "__main__":
    rospy.init_node("hiking_patrol")
    Node().run()
