"""WK navigation -> Hiking motion: pure logic, no ROS. Python 3.8 compatible.

Hiking has only been validated for two motions on the robot:
  * straight ahead at vx = 0.5 m/s (11-04), no simultaneous turning;
  * turning in place with |wz| <= 0.6 rad/s (StandTurn v004), which coasts
    about 7.85 degrees after the stop command.
So a navigation path is followed as "turn in place -> go straight -> stop ->
settle -> re-align", never with a continuous (vx, wz) like TEB produces.

Pieces:
  PathFollower   - global path + pose -> (vx, wz, why)   [default 'path' mode]
  CmdVelShaper   - TEB /cmd_vel -> same envelope           ['cmd_vel' mode]
  Clearance      - LaserScan points in the robot frame -> forward/turn clear
                   (0.6 m box + up to 1.5 m along the planned path)
  HealthMonitor  - pose freshness, pose jumps, relocalization, scan, path age
  IcpTracker     - /localizer/icp_status from wk_ws/patches/0002 (is ICP still matching?)
  Passage        - a stair/step crossing registered in passages.yaml
  plan_route     - direct if possible, otherwise through passages (fewest stairs)
  Navigator      - route legs: plan -> line -> passage -> ...; detour and blocked rules
  PacketEncoder  - the UDP datagram nav_input.py accepts in the author
"""
from collections import namedtuple
import heapq
import json
import math
import os
import time

FORWARD_MPS = 0.5
MAX_WZ = 0.6


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _hypot(ax, ay, bx, by):
    return math.hypot(bx - ax, by - ay)


class FollowerParams(object):
    def __init__(self, **kw):
        self.lookahead_m = 1.0        # carrot distance along the path
        self.goal_tol_m = 0.25        # arrival radius
        self.goal_yaw_tol_rad = math.radians(10.0)
        self.align_enter_rad = math.radians(20.0)  # straight -> stop and re-align
        self.align_ok_rad = math.radians(12.0)     # after settling: go straight if within
        # Stop turning early by the predicted coast = turn_coast_s x the MEASURED yaw rate
        # (2026-12-02, 59 turns: 0.16 s, scatter 2.4 deg). The commanded rate predicted
        # 7.9 deg even when the body had hardly begun to turn, so small turns fell short.
        self.turn_coast_s = 0.16
        self.turn_stop_margin_rad = math.radians(1.0)
        self.settle_s = 1.0           # zero speed between every motion change
        self.turn_wz = MAX_WZ         # v002 at 0.3 rad/s only twisted the waist
        self.wz_ramp = 1.2            # rad/s^2 up-ramp (0 -> 0.6 in 0.5 s)
        self.max_turn_s = 8.0         # a single in-place turn longer than this is abnormal
        # A turn is given up once turn_clear has been False this long, i.e. in two scans (10 Hz):
        # one noisy return at 0.4 m used to end it. At 0.6 rad/s a hand moves ~3 cm meanwhile.
        # STARTING a turn needs a clear scan right now.
        self.turn_block_s = 0.15
        self.max_straight_s = 6.0     # straight segments are cut and re-aligned (v2 plan)
        # Final approach (last leg only): stop about approach_m before the goal, align to
        # final_align_rad, walk the rest and stop early by the measured coast. Values from
        # 117 stops on 2026-12-02: 0.31 +- 0.07 m after >= 0.5 s of walking, 0.27 +- 0.05 m
        # after less; a min_pulse_s command moves 0.21 +- 0.03 m, shorter ones are random.
        self.approach_m = 0.42
        self.coast_m = 0.31
        self.coast_short_m = 0.27
        self.min_pulse_s = 0.2
        self.final_align_rad = math.radians(5.0)
        self.final_align_tries = 3    # then align_ok_rad is good enough
        # One more step only where it helps: the smallest step is ~0.21 m, and turning
        # round shifts the robot by up to 0.35 m, so a small overshoot is left alone.
        self.retry_ahead_m = 0.13
        self.retry_behind_m = 0.18
        self.max_corrections = 2
        for key, value in kw.items():
            if not hasattr(self, key):
                raise KeyError("unknown follower parameter " + key)
            setattr(self, key, float(value))


class PathFollower(object):
    """States: IDLE, SETTLE, TURN, STRAIGHT, DONE. Every transition goes through SETTLE."""

    def __init__(self, params=None):
        self.p = params or FollowerParams()
        self.reset()

    def reset(self, goal_tol=None, yaw_tol=None, lookahead=None):
        """Per-leg tolerances (the Navigator uses tighter ones before a stair passage).

        No goal_tol = the real goal: final approach (see FollowerParams.approach_m).
        """
        self.precise = goal_tol is None
        self.goal_tol = self.p.goal_tol_m if goal_tol is None else float(goal_tol)
        self.yaw_tol = self.p.goal_yaw_tol_rad if yaw_tol is None else float(yaw_tol)
        self.lookahead = self.p.lookahead_m if lookahead is None else float(lookahead)
        self.state = "IDLE"
        self.state_at = None
        self.final = False      # reached the goal position; only the goal yaw is left
        self.run_in = False     # final approach: heading straight for the goal
        self.align_tries = 0
        self.corrections = 0    # extra steps taken from inside goal_tol
        self.yaw_hist = []      # (t, yaw) of the last 0.3 s
        self.turn_sign = 0.0
        self.turn_blocked_at = None    # since when turn_clear has been False during this turn
        self.wz_cmd = 0.0
        self.turns = 0
        self.straights = 0
        self.last_error = None

    def _enter(self, state, now):
        self.state, self.state_at = state, now
        self.turn_blocked_at = None
        if state != "TURN":
            self.wz_cmd = 0.0

    # -- geometry -------------------------------------------------------
    def carrot(self, pose, path):
        """Point on the path about lookahead_m ahead of the closest point."""
        x, y = pose[0], pose[1]
        best, best_d = 0, float("inf")
        for i, (px, py) in enumerate(path):
            d = _hypot(x, y, px, py)
            if d < best_d:
                best, best_d = i, d
        travelled = 0.0
        for i in range(best, len(path) - 1):
            seg = _hypot(path[i][0], path[i][1], path[i + 1][0], path[i + 1][1])
            if travelled + seg >= self.lookahead:
                f = (self.lookahead - travelled) / seg if seg > 1e-9 else 0.0
                return (path[i][0] + f * (path[i + 1][0] - path[i][0]),
                        path[i][1] + f * (path[i + 1][1] - path[i][1]))
            travelled += seg
        return path[-1]

    @staticmethod
    def path_left(pose, path):
        """Length from the closest path point to the end."""
        best = min(range(len(path)), key=lambda i: _hypot(pose[0], pose[1], path[i][0], path[i][1]))
        return sum(_hypot(a[0], a[1], b[0], b[1]) for a, b in zip(path[best:], path[best + 1:]))

    def _yaw_rate(self, now, yaw):
        """Measured yaw rate (rad/s) over the last 0.3 s, None until there is enough history."""
        self.yaw_hist = [(t, a) for t, a in self.yaw_hist if 0.0 <= now - t <= 0.31] + [(now, yaw)]
        if len(self.yaw_hist) < 4 or now - self.yaw_hist[0][0] < 0.14:
            return None
        rel = [(t - now, wrap(a - yaw)) for t, a in self.yaw_hist]
        mt = sum(t for t, _a in rel) / len(rel)
        ma = sum(a for _t, a in rel) / len(rel)
        den = sum((t - mt) ** 2 for t, _a in rel)
        return sum((t - mt) * (a - ma) for t, a in rel) / den

    def heading_error(self, pose, path, goal):
        if self.final:
            if goal[2] is None:
                return 0.0
            return wrap(goal[2] - pose[2])
        cx, cy = (goal[0], goal[1]) if self.run_in else self.carrot(pose, path)
        if _hypot(pose[0], pose[1], cx, cy) < 0.05:
            return 0.0
        return wrap(math.atan2(cy - pose[1], cx - pose[0]) - pose[2])

    # -- control --------------------------------------------------------
    def step(self, now, pose, path, goal, forward_clear=True, turn_clear=True):
        """pose (x, y, yaw); path [(x, y), ...] in the same frame; goal (x, y, yaw|None).

        Returns (vx, wz, why). Never returns forward and turn together.
        """
        if goal is None:
            self.reset()
            return 0.0, 0.0, "no_goal"
        if self.state == "DONE":
            return 0.0, 0.0, "arrived"
        if not path:
            return 0.0, 0.0, "no_path"
        if self.state == "IDLE":
            self._enter("SETTLE", now)
        p = self.p
        rate = self._yaw_rate(now, pose[2])
        dist = _hypot(pose[0], pose[1], goal[0], goal[1])
        if self.precise and not self.final:
            near = p.approach_m + p.coast_m
            if not self.run_in and (dist <= self.goal_tol or (
                    dist <= near and self.path_left(pose, path) <= 1.15 * dist + 0.05)):
                # Close, and the rest of the path is a straight line (no corner to cut).
                self.run_in, self.align_tries = True, 0
                if self.state == "STRAIGHT":
                    self._enter("SETTLE", now)
                    return 0.0, 0.0, "approach_stop"
            elif self.run_in and dist > near + 0.4:
                self.run_in = False        # carried away: follow the path again
        elif not self.final and dist <= self.goal_tol:
            self.final = True
            if self.state != "SETTLE":
                self._enter("SETTLE", now)
        err = self.heading_error(pose, path, goal)
        self.last_error = err

        if self.state == "STRAIGHT":
            if not forward_clear:
                self._enter("SETTLE", now)
                return 0.0, 0.0, "blocked_forward"
            if self.run_in and not self.final:
                walked = now - self.state_at
                coast = p.coast_m if walked >= 0.5 else p.coast_short_m
                if (walked >= p.min_pulse_s - 1e-6 and dist * math.cos(err) <= coast) or walked > p.max_straight_s:
                    self._enter("SETTLE", now)
                    return 0.0, 0.0, "run_in_stop"
                return FORWARD_MPS, 0.0, "straight"
            if abs(err) > p.align_enter_rad:
                self._enter("SETTLE", now)
                return 0.0, 0.0, "drifted_realign"
            if now - self.state_at > p.max_straight_s:
                self._enter("SETTLE", now)
                return 0.0, 0.0, "segment_end"
            return FORWARD_MPS, 0.0, "straight"

        if self.state == "TURN":
            if turn_clear:
                self.turn_blocked_at = None
            elif self.turn_blocked_at is None:
                self.turn_blocked_at = now
            if self.turn_blocked_at is not None and now - self.turn_blocked_at >= p.turn_block_s - 1e-6:
                self._enter("SETTLE", now)
                return 0.0, 0.0, "blocked_turn"
            rate = self.wz_cmd if rate is None else min(max(rate * self.turn_sign, 0.0), 1.0)
            stop_band = p.turn_coast_s * rate + p.turn_stop_margin_rad
            if (abs(err) <= stop_band or math.copysign(1.0, err) != self.turn_sign
                    or now - self.state_at > p.max_turn_s):
                why = "turn_timeout" if now - self.state_at > p.max_turn_s else "turn_done"
                self._enter("SETTLE", now)
                return 0.0, 0.0, why
            self.wz_cmd = min(p.turn_wz, self.wz_cmd + p.wz_ramp * 0.05)
            return 0.0, self.turn_sign * self.wz_cmd, "turn"

        # SETTLE: zero for settle_s, then decide the next motion.
        if now - self.state_at < p.settle_s:
            return 0.0, 0.0, "settle"
        if self.run_in and not self.final:
            if dist > self.goal_tol or self._worth_a_step(dist, err, forward_clear, turn_clear):
                return self._run_in(now, dist, err, forward_clear, turn_clear)
            self.final = True
            err = self.last_error = self.heading_error(pose, path, goal)
        if self.final:
            if goal[2] is None or abs(err) <= self.yaw_tol:
                self._enter("DONE", now)
                return 0.0, 0.0, "arrived"
            return self._start_turn(now, err, turn_clear)
        if abs(err) > p.align_ok_rad:
            return self._start_turn(now, err, turn_clear)
        if not forward_clear:
            return 0.0, 0.0, "blocked_forward"
        self.straights += 1
        self._enter("STRAIGHT", now)
        return FORWARD_MPS, 0.0, "straight"

    def _worth_a_step(self, dist, err, forward_clear, turn_clear):
        """Standing inside goal_tol: would one more step bring the robot closer?"""
        p = self.p
        if self.corrections >= p.max_corrections:
            return False
        if dist <= (p.retry_ahead_m if abs(err) <= math.radians(60.0) else p.retry_behind_m):
            return False
        return forward_clear if abs(err) <= p.align_ok_rad else turn_clear

    def _run_in(self, now, dist, err, forward_clear, turn_clear):
        p = self.p
        tol = p.final_align_rad if self.align_tries < p.final_align_tries else p.align_ok_rad
        if abs(err) > tol and (turn_clear or abs(err) > p.align_ok_rad):
            if turn_clear:
                self.align_tries += 1
            return self._start_turn(now, err, turn_clear)
        if not forward_clear:
            return 0.0, 0.0, "blocked_forward"
        if dist <= self.goal_tol:
            self.corrections += 1
        self.align_tries = 0
        self.straights += 1
        self._enter("STRAIGHT", now)
        return FORWARD_MPS, 0.0, "straight"

    def _start_turn(self, now, err, turn_clear):
        if not turn_clear:
            return 0.0, 0.0, "blocked_turn"
        self.turns += 1
        self.turn_sign = math.copysign(1.0, err)
        self._enter("TURN", now)
        self.wz_cmd = self.p.wz_ramp * 0.05
        return 0.0, self.turn_sign * self.wz_cmd, "turn"


class CmdVelShaper(object):
    """TEB /cmd_vel -> {straight 0.5, turn +-0.6, zero} with a zero gap between."""

    def __init__(self, turn_enter=0.35, forward_enter=0.15, settle_s=0.5):
        self.turn_enter, self.forward_enter, self.settle_s = turn_enter, forward_enter, settle_s
        self.mode, self.mode_at = "ZERO", None

    def step(self, now, vx, wz, forward_clear=True, turn_clear=True):
        want = ("TURN+" if wz >= self.turn_enter else "TURN-" if wz <= -self.turn_enter
                else "STRAIGHT" if vx >= self.forward_enter else "ZERO")
        if want == "STRAIGHT" and not forward_clear:
            want = "ZERO"
        if want.startswith("TURN") and not turn_clear:
            want = "ZERO"
        if want != self.mode:
            if self.mode != "ZERO":
                self.mode, self.mode_at = "ZERO", now
                return 0.0, 0.0, "switch_settle"
            if self.mode_at is not None and now - self.mode_at < self.settle_s:
                return 0.0, 0.0, "switch_settle"
            self.mode, self.mode_at = want, now
        if self.mode == "STRAIGHT":
            return FORWARD_MPS, 0.0, "teb_straight"
        if self.mode == "TURN+":
            return 0.0, MAX_WZ, "teb_turn"
        if self.mode == "TURN-":
            return 0.0, -MAX_WZ, "teb_turn"
        return 0.0, 0.0, "teb_zero"


def _dist_to_polyline(px, py, poly):
    best = float("inf")
    if len(poly) == 1:
        return _hypot(px, py, poly[0][0], poly[0][1])
    for (ax, ay), (bx, by) in zip(poly, poly[1:]):
        dx, dy = bx - ax, by - ay
        seg2 = dx * dx + dy * dy
        f = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
        best = min(best, _hypot(ax + f * dx, ay + f * dy, px, py))
    return best


def path_in_robot(pose, path, ahead_m, step_m=0.1):
    """The next ahead_m of path (from its closest point), in the robot frame.

    pose (x, y, yaw) in the path frame; x of the result points along yaw.
    Thinned to about one point per step_m. Empty if there is no path.
    """
    if not path:
        return []
    x, y, yaw = pose
    best = min(range(len(path)), key=lambda i: _hypot(x, y, path[i][0], path[i][1]))
    c, s = math.cos(yaw), math.sin(yaw)
    out, travelled, since = [], 0.0, step_m
    for i in range(best, len(path)):
        if i > best:
            seg = _hypot(path[i - 1][0], path[i - 1][1], path[i][0], path[i][1])
            travelled += seg
            since += seg
        if since >= step_m or i == len(path) - 1 or travelled >= ahead_m:
            dx, dy = path[i][0] - x, path[i][1] - y
            out.append((c * dx + s * dy, -s * dx + c * dy))
            since = 0.0
        if travelled >= ahead_m:
            break
    return out


class Clearance(object):
    """Scan points (x, y) in the robot frame. NOT the A1 safety brake of the v2 plan.

    The inverted MID-360 has an estimated ~0.9 m near-ground blind ring, and the
    scan holds only what obstacle_filter.py accepts (by height above the floor), so
    things below 0.1 m are invisible. Self hits (arms) are ignored inside self_r.

    Forward check (only matters for walking straight), |y| <= half_width:
      no path_ahead (line/passage legs, TEB mode): 0 < x <= forward_m blocks.
      with path_ahead (plan legs, robot frame):
        0 < x <= stop_m                 blocks always (stopping distance);
        stop_m < x <= forward_far_m     blocks only within half_width of the
                                        planned path ahead, and only as far as the
                                        path goes plus goal_margin_m: the wall behind
                                        the goal is not in the way.
    Why along the path: a person walking towards the robot closes at ~1.7 m/s,
    so 1.0 m is used up by scan + bridge + Hiking slow-down; but a heading box
    of 1.0-1.5 m also sees the wall behind a corridor corner while the path
    still turns away from it, and then holds zero there for good (the follower
    only turns for errors above align_ok). Sim: 1.2 m corridor corner, heading
    box 1.0 m -> 9/10 seeds stuck.
    Near a goal (2026-12-02): the goal margin, and goal_half_width_m within goal_near_m of
    the goal, let the robot reach goals 0.40-0.50 m from a wall (MAP_301 grid, see
    tests/test_near_wall.py). NOT narrower along the whole path: a detour then passes a
    corner so close that the robot ends up inside turn_r_m and can never turn again
    (tests/test_patrol_core.py, blocked aisle). The 0.6 m stopping distance is unchanged.
    """

    # turn_r 0.4: G1 hands hang ~0.25-0.3 m from the body axis. 0.5 trapped the
    # robot beside anything a detour passes at 0.5 m (it could never re-align).
    def __init__(self, forward_m=1.0, half_width_m=0.35, turn_r_m=0.4, self_r_m=0.3,
                 stop_m=0.6, forward_far_m=1.5, goal_margin_m=0.15, goal_near_m=1.0,
                 goal_half_width_m=0.30):
        self.forward_m, self.half_width_m = float(forward_m), float(half_width_m)
        self.goal_margin_m, self.goal_near_m = float(goal_margin_m), float(goal_near_m)
        self.goal_half_width_m = float(goal_half_width_m)
        self.turn_r_m, self.self_r_m = float(turn_r_m), float(self_r_m)
        self.stop_m = float(stop_m)
        self.forward_far_m = max(float(forward_far_m), self.stop_m)
        self.block = None       # last evaluate(): None, "near", "stop" or "path"

    def evaluate(self, points, half_width=None, path_ahead=None):
        half_width = self.half_width_m if half_width is None else half_width
        turn_clear, nearest = True, None
        block = None
        far = self.forward_far_m
        if path_ahead:
            # Length still to walk. path_in_robot() returns more than forward_far_m of a
            # longer path, so this only bites near the end of the path (the goal).
            left = math.hypot(*path_ahead[0]) + sum(_hypot(a[0], a[1], b[0], b[1])
                                                    for a, b in zip(path_ahead, path_ahead[1:]))
            far = min(far, left + self.goal_margin_m)
            if left <= self.goal_near_m:
                half_width = min(half_width, self.goal_half_width_m)
        for x, y in points:
            r = math.hypot(x, y)
            if not math.isfinite(r) or r < self.self_r_m:
                continue
            if nearest is None or r < nearest:
                nearest = r
            if r <= self.turn_r_m:
                turn_clear = False
            if block in ("near", "stop") or abs(y) > half_width or x <= 0.0:
                continue
            if not path_ahead:
                if x <= self.forward_m:
                    block = "near"
            elif x <= self.stop_m:
                block = "stop"
            elif (block is None and x <= far
                  and _dist_to_polyline(x, y, path_ahead) <= half_width):
                block = "path"
        self.block = block
        return block is None, turn_clear, nearest


class HealthMonitor(object):
    """Every reason here means 'send health=false' (the author holds zero).

    loc_suspect (2026-11-30): in the 11-27 corridor run the map pose slid ~2 m
    along the corridor while the robot stood still (after R2). Small 1 Hz ICP
    corrections can add up to that without any single step being a pose_jump.
    So: once every command sent for loc_quiet_s was zero (or Hiking could not
    have adopted it: health false, nothing sent, shadow mode), the pose at that
    moment is the anchor; if the map pose then moves more than loc_suspect_m or
    turns more than loc_suspect_rad from the anchor while still quiet, the
    localization is suspect. Latched until reset_loc_suspect() (a new goal or
    /hiking_nav/loc_reset). loc_quiet_s 2.0 s covers Hiking's coast after a
    stop (forward lag ~0.4 s, turn coast ~7.9 deg in ~0.23 s). loc_suspect_m
    <= 0 disables the check. It does not fix a slide; it only refuses to drive
    on a pose that moved while the robot should not have.

    Review 2026-11-30 (second pass):
      * The latch refuses only DRIVING: check(goal_active=False) skips it, so with
        no goal the bridge sends a healthy zero. Hiking enters AUTO_NAV only on a
        healthy stream, and the operator's L1 into AUTO_NAV (after which the patrol
        sends a goal, which unlatches) is the acknowledgement. Before, the latch
        kept health false with no goal too, every L1 was refused and nothing could
        unlatch it without ROS access.
      * The anchor is a LOCALIZED pose only (pose_sample(localized=...), settled
        for loc_settle_s). Before relocalization WK publishes map->local as
        identity, and the seed relocalization then moves the map pose to the
        start mark: that latched at every boot.
    """

    # nav_input.envelope(): below these the author sends zero anyway
    ADOPT_VX = 0.25
    ADOPT_WZ = 0.05

    def __init__(self, pose_ttl=0.3, scan_ttl=0.5, path_ttl=3.0, jump_m=0.25,
                 jump_rad=math.radians(10.0), jump_hold_s=1.0, reloc_ttl=3.0,
                 loc_quiet_s=2.0, loc_suspect_m=0.3, loc_suspect_rad=math.radians(10.0),
                 loc_settle_s=1.0, floor_ttl=5.0):
        self.pose_ttl, self.scan_ttl, self.path_ttl = pose_ttl, scan_ttl, path_ttl
        self.jump_m, self.jump_rad, self.jump_hold_s = jump_m, jump_rad, jump_hold_s
        self.reloc_ttl = reloc_ttl
        self.floor_ttl = float(floor_ttl)
        self.loc_quiet_s, self.loc_suspect_m = float(loc_quiet_s), float(loc_suspect_m)
        self.loc_suspect_rad = float(loc_suspect_rad)
        # A new localization moves map->local once (the TF follows the ICP status by up to
        # one lidar frame): anchor only after it has been localized this long.
        self.loc_settle_s = float(loc_settle_s)
        self.localized_since = None
        self.last_pose = None
        self.jump_until = None
        self.jumps = 0
        self.quiet_since = None     # every command since then was zero / not adopted
        self.quiet_anchor = None    # pose once quiet for loc_quiet_s
        self.still_moved = None     # (m, deg) of the pose from the anchor, for the log
        self.loc_suspect = None     # latched: dict with what moved
        self.loc_suspects = 0

    def command_sample(self, now, vx, wz, adopted=True):
        """What the bridge sent this cycle; adopted False = Hiking cannot be moving on it."""
        if adopted and (vx >= self.ADOPT_VX or abs(wz) >= self.ADOPT_WZ):
            self.quiet_since = self.quiet_anchor = self.still_moved = None
        elif self.quiet_since is None:
            self.quiet_since = now

    def reset_loc_suspect(self, now=None):
        """New goal or explicit reset: unlatch and re-anchor on the next pose sample."""
        self.loc_suspect = None
        self.quiet_anchor = self.still_moved = None

    def pose_sample(self, now, pose, localized=True):
        """localized: the localization check passes now (False = the pose is no reference)."""
        if self.last_pose is not None:
            t0, p0 = self.last_pose
            dt = max(now - t0, 1e-3)
            # Hiking at 0.5 m/s moves 0.025 m per 50 ms; a bigger step is a
            # relocalization jump (WK corrects map->local at 1 Hz) or an error.
            if (math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > self.jump_m + 0.6 * dt
                    or abs(wrap(pose[2] - p0[2])) > self.jump_rad + 0.8 * dt):
                self.jumps += 1
                self.jump_until = now + self.jump_hold_s
        self.last_pose = (now, pose)
        if not localized:
            self.localized_since = None
        elif self.localized_since is None:
            self.localized_since = now
        if self.localized_since is None or now - self.localized_since < self.loc_settle_s:
            # Not a reference yet: an unlocalized pose (map->local identity before the
            # relocalization) or one that may still jump to the new localization.
            self.quiet_anchor = self.still_moved = None
            return
        if (self.loc_suspect_m <= 0.0 or self.quiet_since is None
                or now - self.quiet_since < self.loc_quiet_s):
            return
        if self.quiet_anchor is None:
            self.quiet_anchor = pose
            return
        a = self.quiet_anchor
        moved = math.hypot(pose[0] - a[0], pose[1] - a[1])
        turned = abs(wrap(pose[2] - a[2]))
        self.still_moved = (moved, math.degrees(turned))
        if self.loc_suspect is None and (moved > self.loc_suspect_m or turned > self.loc_suspect_rad):
            self.loc_suspects += 1
            self.loc_suspect = {"at": now, "moved_m": round(moved, 3),
                                "turned_deg": round(math.degrees(turned), 1),
                                "quiet_s": round(now - self.quiet_since, 2),
                                "anchor": [round(v, 3) for v in a], "pose": [round(v, 3) for v in pose]}

    def localized(self, reloc_ok, reloc_age):
        """The same test as check()'s not_localized, for pose_sample(localized=...)."""
        return reloc_ok is True and reloc_age is not None and reloc_age <= self.reloc_ttl

    def check(self, now, pose_age, scan_age, path_age, reloc_ok, reloc_age, need_path=True,
              goal_active=True, floor_age=None):
        """goal_active False (no goal): a latched loc_suspect does not make health false.

        floor_age: seconds since obstacle_filter last fitted the floor; None = not used (plain
        scan, or a stair passage, where there is no floor to fit). Without a floor the heights
        in /scan are a guess.
        """
        if pose_age is None or pose_age > self.pose_ttl:
            return "pose_stale"
        if self.loc_suspect is not None and goal_active:
            return "loc_suspect"
        if self.jump_until is not None and now < self.jump_until:
            return "pose_jump"
        if not self.localized(reloc_ok, reloc_age):
            return "not_localized"
        if scan_age is None or scan_age > self.scan_ttl:
            return "scan_stale"
        if floor_age is not None and floor_age > self.floor_ttl:
            return "floor_lost"
        if need_path and (path_age is None or path_age > self.path_ttl):
            return "path_stale"
        return None


class IcpTracker(object):
    """Every ICP attempt of the patched WK localizer (wk_ws/patches/0002).

    /slam_reloc_check is latched true after the first relocalization, so it
    cannot tell that ICP stopped matching the map later. Here ok means: the
    last successful ICP is at most ttl seconds old (loop_rate 1 Hz -> up to two
    failures in a row are tolerated).
    """

    def __init__(self, ttl=3.0):
        self.ttl = float(ttl)
        self.last_at = None
        self.ok_at = None
        self.last = None
        self.bad_msgs = 0

    def on_status(self, now, text):
        try:
            value = json.loads(text)
        except ValueError:
            value = None
        if not isinstance(value, dict) or type(value.get("ok")) is not bool:
            self.bad_msgs += 1
            return
        self.last_at, self.last = now, value
        if value["ok"]:
            self.ok_at = now

    def state(self, now):
        """(ok, age of the last success or None) - fed to HealthMonitor as reloc_ok/reloc_age."""
        if self.ok_at is None:
            return False, None
        age = now - self.ok_at
        return age <= self.ttl, age


# ------------------------------------------------------------------ passages
def _finite_xy(value, what):
    try:
        x, y = (float(v) for v in value)
    except (TypeError, ValueError):
        raise ValueError(what + " must be [x, y]")
    if not (math.isfinite(x) and math.isfinite(y)):
        raise ValueError(what + " must be finite")
    return x, y


class Passage(object):
    """A straight crossing over stairs or a step, registered by hand.

    a and b are on FLAT ground, at least ~0.5 m away from the nearest riser,
    and the line a-b crosses the risers at right angles. The stairs themselves
    must be painted occupied in the 2D map, so the planner never routes over
    them on its own; only this straight line goes across. Inside a passage the
    robot never turns: it walks straight at 0.5 m/s, holds zero for a person
    (high-band scan), and holds for good if it drifts off the line.
    """
    KINDS = ("stairs", "step")

    def __init__(self, name, kind, a, b, half_width=0.2, clear_half_width=0.3, pre_m=1.0):
        if not isinstance(name, str) or not name:
            raise ValueError("passage name must be a non-empty string")
        if kind not in self.KINDS:
            raise ValueError("passage %s: kind must be one of %s" % (name, self.KINDS))
        self.name, self.kind = name, kind
        self.a, self.b = _finite_xy(a, name + ".a"), _finite_xy(b, name + ".b")
        self.length = _hypot(self.a[0], self.a[1], self.b[0], self.b[1])
        if self.length < 0.5:
            raise ValueError("passage %s: a and b must be at least 0.5 m apart" % name)
        self.half_width, self.clear_half_width, self.pre_m = (
            float(half_width), float(clear_half_width), float(pre_m))
        if not (0.05 <= self.half_width <= 1.0 and 0.1 <= self.clear_half_width <= 1.0
                and 0.5 <= self.pre_m <= 3.0):
            raise ValueError("passage %s: half_width 0.05..1, clear_half_width 0.1..1, pre_m 0.5..3" % name)

    def end(self, which):
        return self.a if which == "a" else self.b

    @staticmethod
    def other(which):
        return "b" if which == "a" else "a"

    def unit(self, entry):
        sx, sy = self.end(entry)
        ex, ey = self.end(self.other(entry))
        return (ex - sx) / self.length, (ey - sy) / self.length

    def heading(self, entry):
        ux, uy = self.unit(entry)
        return math.atan2(uy, ux)

    def pre_point(self, entry):
        """Approach point pre_m before the entry end, on the passage line."""
        sx, sy = self.end(entry)
        ux, uy = self.unit(entry)
        return sx - self.pre_m * ux, sy - self.pre_m * uy

    def frame(self, entry, xy):
        """(along, cross) of a point relative to the entry end, along the crossing."""
        sx, sy = self.end(entry)
        ux, uy = self.unit(entry)
        dx, dy = xy[0] - sx, xy[1] - sy
        return dx * ux + dy * uy, -dx * uy + dy * ux

    def contains(self, xy, margin=0.3):
        along, cross = self.frame("a", xy)
        return -margin <= along <= self.length + margin and abs(cross) <= self.half_width + margin


def load_passages(data):
    """data = parsed passages.yaml: {"passages": [{name, kind, a, b, ...}, ...]}."""
    if data is None:
        return []
    if not isinstance(data, dict) or set(data) - {"passages"}:
        raise ValueError("passages file must be a mapping with one key: passages")
    out, names = [], set()
    for item in data.get("passages") or []:
        if not isinstance(item, dict):
            raise ValueError("each passage must be a mapping")
        unknown = set(item) - {"name", "kind", "a", "b", "half_width", "clear_half_width", "pre_m"}
        if unknown:
            raise ValueError("unknown passage keys: %s" % sorted(unknown))
        passage = Passage(**item)
        if passage.name in names:
            raise ValueError("duplicate passage name " + passage.name)
        names.add(passage.name)
        out.append(passage)
    return out


def plan_route(start, goal_xy, passages, plan_len, penalty_m=3.0):
    """Choose how to reach goal_xy: [] = directly, else [(passage, entry), ...] in order.

    plan_len(from_xy, to_xy) -> path length in m, or None if the planner finds
    no path. Use the STATIC-map planner, so a person standing in a corridor
    cannot send the robot over the stairs instead. A direct path always wins (avoid stairs whenever possible);
    otherwise Dijkstra over passage ends, each crossing costs its length plus
    penalty_m. Returns None when the goal cannot be reached.
    """
    if plan_len(start, goal_xy) is not None:
        return []
    best, prev, tie = {"S": 0.0}, {}, 0
    heap = [(0.0, tie, "S")]
    while heap:
        dist, _t, node = heapq.heappop(heap)
        if dist > best.get(node, float("inf")):
            continue
        if node == "G":
            steps = []
            while node != "S":
                node, crossing = prev[node]
                if crossing is not None:
                    steps.append(crossing)
            return [(passages[i], entry) for i, entry in reversed(steps)]
        here = start if node == "S" else passages[node[0]].end(node[1])
        edges = []
        length = plan_len(here, goal_xy) if node != "S" else None
        if length is not None:
            edges.append(("G", dist + length, None))
        for i, p in enumerate(passages):
            if node != "S" and node[0] == i:
                continue
            for entry in ("a", "b"):
                length = plan_len(here, p.pre_point(entry))
                if length is not None:
                    edges.append(((i, p.other(entry)), dist + length + p.pre_m + p.length + penalty_m,
                                  (i, entry)))
        for target, cost, crossing in edges:
            if cost < best.get(target, float("inf")):
                best[target], prev[target] = cost, (node, crossing)
                tie += 1
                heapq.heappush(heap, (cost, tie, target))
    return None


def path_deviation(path, nominal, skip_m=1.0, stride=4):
    """Largest distance of `path` (after its first skip_m) from the nominal polyline."""
    if not path or not nominal:
        return 0.0
    segs = list(zip(nominal, nominal[1:])) or [(nominal[0], nominal[0])]
    worst, travelled = 0.0, 0.0
    for i, (px, py) in enumerate(path):
        if i:
            travelled += _hypot(path[i - 1][0], path[i - 1][1], px, py)
        if travelled < skip_m or (i % stride and i != len(path) - 1):
            continue
        best = float("inf")
        for (ax, ay), (bx, by) in segs:
            dx, dy = bx - ax, by - ay
            seg2 = dx * dx + dy * dy
            f = 0.0 if seg2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / seg2))
            best = min(best, _hypot(ax + f * dx, ay + f * dy, px, py))
        worst = max(worst, best)
    return worst


# ----------------------------------------------------------------- navigator
Clear = namedtuple("Clear", "fwd turn fwd_high")


class Leg(object):
    """kind: plan (move_base path to target), line (fixed straight path to a
    passage entry, high-band clearance), passage (straight crossing)."""

    def __init__(self, kind, target, yaw=None, tol=None, yaw_tol=None, path=None,
                 passage=None, entry=None):
        self.kind, self.target, self.yaw = kind, target, yaw
        self.tol, self.yaw_tol, self.path = tol, yaw_tol, path
        self.passage, self.entry = passage, entry

    def describe(self):
        out = {"kind": self.kind, "target": [round(self.target[0], 3), round(self.target[1], 3)]}
        if self.passage is not None:
            out["passage"], out["entry"] = self.passage.name, self.entry
        return out


class NavParams(object):
    def __init__(self, **kw):
        self.detour_wait_s = 3.0        # blocked this long = static obstacle -> detours allowed
        self.detour_max_dev_m = 1.0     # a detour may leave the nominal path by at most this
        self.nominal_dev_m = 0.3        # below this a new plan is "the same route"
        self.dev_skip_m = 1.0           # ignore the first metre of a new plan (starts at the robot)
        self.detour_lookahead_m = 0.6   # shorter carrot while detouring: hug the plan
        self.blocked_alarm_s = 60.0     # still holding zero after this: report blocked_long
        self.pre_tol_m = 0.3            # arrival radius at the approach point
        self.entry_tol_m = 0.15         # arrival radius at the passage entry
        self.entry_yaw_tol_rad = math.radians(5.0)
        self.entry_check_cross_m = 0.12
        self.entry_check_yaw_rad = math.radians(8.0)
        self.entry_retries = 2
        self.passage_drift_rad = math.radians(15.0)
        self.passage_timeout_factor = 3.0   # x the nominal crossing time at 0.5 m/s
        self.passage_timeout_extra_s = 5.0
        self.settle_s = 1.0
        self.route_retry_s = 5.0
        for key, value in kw.items():
            if not hasattr(self, key):
                raise KeyError("unknown navigator parameter " + key)
            setattr(self, key, int(value) if key == "entry_retries" else float(value))


class Navigator(object):
    """Goal -> legs -> (vx, wz, why). Pure logic; the ROS node feeds plans and scans.

    Obstacle rules (2026-11-27 decision): anything in the way = zero-speed
    hold. Only an obstacle that keeps blocking for detour_wait_s (a standing
    person, an object) may be passed by a new plan, and only if that plan stays
    within detour_max_dev_m of the route's first (nominal) plan. A moving person
    normally clears in less than detour_wait_s, so the robot just waits.
    An empty live plan keeps the current path (see offer_path): the scan stops
    the robot at a real blockage, and with no detour it holds zero for good.
    """

    def __init__(self, passages=(), follower_params=None, params=None):
        self.passages = list(passages)
        self.p = params or NavParams()
        self.follower = PathFollower(follower_params)
        self.goal = None
        self.goal_id = 0
        self._clear_route()

    # -- goal / route ----------------------------------------------------
    def _clear_route(self):
        self.legs, self.idx = None, 0
        self.route_error, self.route_error_at = None, None
        self.crossings = 0
        self._start_leg()

    def _start_leg(self):
        self.path, self.nominal, self.planner_ok_at = [], None, None
        self.empty_since = None         # live plans empty since (planner alive, no way through)
        self.detour_active, self.last_dev, self.detours = False, None, getattr(self, "detours", 0)
        self.blocked_since = None
        self.ps_state, self.ps_at, self.ps_last, self.run_time = "CHECK", None, None, 0.0
        self.hold_why = None
        leg = self.leg()
        if leg is None or leg.kind == "passage":
            self.follower.reset()
        else:
            self.follower.reset(goal_tol=leg.tol, yaw_tol=leg.yaw_tol)

    def set_goal(self, goal):
        """goal (x, y, yaw|None). Returns None or a rejection reason."""
        for p in self.passages:
            if p.contains(goal[:2]):
                return "goal_in_passage:" + p.name
        self.goal = goal
        self.goal_id += 1
        self.retries = 0
        self._clear_route()
        return None

    def cancel(self):
        self.goal = None
        self.goal_id += 1
        self._clear_route()

    def route_request(self, now):
        """(goal_id, goal) when a route must be computed, else None."""
        if self.goal is None or self.legs is not None:
            return None
        if self.route_error_at is not None and now - self.route_error_at < self.p.route_retry_s:
            return None
        return self.goal_id, self.goal

    def set_route(self, goal_id, route, now):
        if goal_id != self.goal_id or self.goal is None:
            return False
        if route is None:
            self.route_error, self.route_error_at = "no_route", now
            return False
        legs = []
        for passage, entry in route:
            legs += self._approach_legs(passage, entry)
            legs.append(Leg("passage", passage.end(passage.other(entry)), passage.heading(entry),
                            passage=passage, entry=entry))
        legs.append(Leg("plan", self.goal[:2], self.goal[2]))
        self.legs, self.idx = legs, 0
        self.route_error = self.route_error_at = None
        self._start_leg()
        return True

    def _approach_legs(self, passage, entry):
        pre = passage.pre_point(entry)
        start = passage.end(entry)
        line = [(pre[0] + (start[0] - pre[0]) * i / 10.0, pre[1] + (start[1] - pre[1]) * i / 10.0)
                for i in range(11)]
        return [Leg("plan", pre, None, tol=self.p.pre_tol_m),
                Leg("line", start, passage.heading(entry), tol=self.p.entry_tol_m,
                    yaw_tol=self.p.entry_yaw_tol_rad, path=line, passage=passage, entry=entry)]

    def leg(self):
        if self.legs is None or self.idx >= len(self.legs):
            return None
        return self.legs[self.idx]

    def _next_leg(self):
        leg = self.leg()
        if leg is not None and leg.kind == "passage":
            self.crossings += 1
        self.idx += 1
        self._start_leg()

    # -- planner interface -------------------------------------------------
    def plan_request(self):
        """(goal_id, leg index, target xy, yaw|None, need_nominal) for a plan leg, else None.

        need_nominal: ask the STATIC-map planner first (offer_nominal). The
        nominal path is what the 1 m detour limit is measured against, so it
        must not contain today's people and boxes.
        """
        leg = self.leg()
        if leg is None or leg.kind != "plan":
            return None
        return self.goal_id, self.idx, leg.target, leg.yaw, self.nominal is None

    def offer_nominal(self, goal_id, idx, path):
        leg = self.leg()
        if goal_id != self.goal_id or idx != self.idx or leg is None or leg.kind != "plan" or not path:
            return False
        self.nominal = path
        return True

    def offer_path(self, goal_id, idx, path, now):
        """A live move_base plan (static map + obstacles from /scan)."""
        leg = self.leg()
        if goal_id != self.goal_id or idx != self.idx or leg is None or leg.kind != "plan":
            return "stale"
        if self.nominal is None:
            return "no_nominal"
        self.planner_ok_at = now
        if not path:
            # The planner answered and found no way through the LIVE costmap (a box,
            # a person, or ghost cells nobody has cleared). Keep the current path:
            # stopping is decided by the live scan (Clearance), not by the costmap,
            # and ghosts only clear once the robot is within raytrace_range of them.
            # A real blockage stops the robot at the forward zones; with no plan there
            # is no detour, so it holds zero -> blocked_long. (Before 2026-11-30 an
            # empty plan went path_stale = health false after path_ttl: same zero
            # speed but no blocked_long, and a ghost seen from afar stalled for good.)
            # Only a planner that does not answer at all goes path_stale.
            if self.empty_since is None:
                self.empty_since = now
            if not self.path:
                self.path = self.nominal
                return "empty_on_nominal"
            return "empty"
        self.empty_since = None
        if not self.path:
            if path_deviation(path, self.nominal, self.p.dev_skip_m) > self.p.nominal_dev_m:
                self.path = self.nominal   # something is already in the way: start on the nominal
                return "start_on_nominal"
            self.path = path
            return "first"
        dev = path_deviation(path, self.nominal, self.p.dev_skip_m)
        self.last_dev = dev
        blocked_for = 0.0 if self.blocked_since is None else now - self.blocked_since
        limit = (self.p.detour_max_dev_m if self.detour_active or blocked_for >= self.p.detour_wait_s
                 else self.p.nominal_dev_m)
        if dev > limit:
            return "rejected_deviation"   # keep following the previous path
        self.path = path
        if dev > self.p.nominal_dev_m and not self.detour_active:
            self.detour_active = True
            self.detours += 1
            self.follower.lookahead = self.p.detour_lookahead_m
            return "detour"
        if dev <= self.p.nominal_dev_m and self.detour_active:
            self.detour_active = False
            self.follower.lookahead = self.follower.p.lookahead_m
            return "rejoined"
        return "accepted"

    def needs_path(self):
        """The health check must see a live planner only on a plan leg with a path."""
        leg = self.leg()
        return leg is not None and leg.kind == "plan" and bool(self.path)

    def path_age(self, now):
        return None if self.planner_ok_at is None else now - self.planner_ok_at

    def forward_path(self):
        """The path whose next metres the far forward zone looks along (plan legs only)."""
        leg = self.leg()
        if leg is None or leg.kind != "plan" or not self.path:
            return None
        return self.path

    def needs_scan_high(self):
        leg = self.leg()
        return leg is not None and leg.kind in ("line", "passage")

    def clear_half_width(self):
        leg = self.leg()
        return None if leg is None or leg.passage is None else leg.passage.clear_half_width

    # -- control -------------------------------------------------------------
    def interrupt(self, now):
        """Health went bad (the author holds zero): restart motions from settle."""
        if self.follower.state in ("TURN", "STRAIGHT"):
            self.follower._enter("SETTLE", now)
        if self.ps_state == "RUN":
            self.ps_state, self.ps_at = "SETTLE", now

    def _blocked(self, now, why):
        if self.blocked_since is None:
            self.blocked_since = now
        if now - self.blocked_since >= self.p.blocked_alarm_s:
            return "blocked_long:" + why
        return why

    def step(self, now, pose, clear):
        if self.goal is None:
            return 0.0, 0.0, "no_goal"
        if self.legs is None:
            return 0.0, 0.0, self.route_error or "routing"
        leg = self.leg()
        if leg is None:
            return 0.0, 0.0, "arrived"
        if leg.kind == "passage":
            return self._passage_step(now, pose, leg, clear)
        path = leg.path if leg.kind == "line" else self.path
        if not path:
            return 0.0, 0.0, "waiting_plan"
        fwd = clear.fwd_high if leg.kind == "line" else clear.fwd
        vx, wz, why = self.follower.step(now, pose, path, (leg.target[0], leg.target[1], leg.yaw),
                                         fwd, clear.turn)
        if why == "arrived":
            self._next_leg()
            return 0.0, 0.0, "leg_done" if self.leg() is not None else "arrived"
        if why in ("blocked_forward", "blocked_turn"):
            return vx, wz, self._blocked(now, why)
        if vx or wz:
            self.blocked_since = None
        return vx, wz, why

    def _passage_step(self, now, pose, leg, clear):
        p, entry, n = leg.passage, leg.entry, self.p
        along, cross = p.frame(entry, pose[:2])
        yaw_err = wrap(p.heading(entry) - pose[2])
        if self.ps_state == "CHECK":
            if abs(yaw_err) > n.entry_check_yaw_rad or abs(cross) > n.entry_check_cross_m:
                if self.retries < n.entry_retries:
                    self.retries += 1
                    self.legs[self.idx:self.idx] = self._approach_legs(p, entry)
                    self._start_leg()
                    return 0.0, 0.0, "passage_entry_retry"
                self.ps_state, self.hold_why = "HOLD", "passage_entry_misaligned"
            else:
                self.ps_state, self.ps_at = "SETTLE", now
        if self.ps_state == "HOLD":
            return 0.0, 0.0, self.hold_why
        if along >= p.length:
            self._next_leg()
            return 0.0, 0.0, "passage_done"
        if abs(cross) > p.half_width or abs(yaw_err) > n.passage_drift_rad:
            self.ps_state, self.hold_why = "HOLD", "passage_drift"
            return 0.0, 0.0, self.hold_why
        if self.run_time > (p.length / FORWARD_MPS) * n.passage_timeout_factor + n.passage_timeout_extra_s:
            self.ps_state, self.hold_why = "HOLD", "passage_timeout"
            return 0.0, 0.0, self.hold_why
        if not clear.fwd_high:
            self.ps_state, self.ps_at = "SETTLE", now
            return 0.0, 0.0, self._blocked(now, "passage_blocked")
        if self.ps_state == "SETTLE":
            if now - self.ps_at < n.settle_s:
                return 0.0, 0.0, "passage_settle"
            self.ps_state, self.ps_last = "RUN", now
        self.run_time += now - self.ps_last
        self.ps_last = now
        self.blocked_since = None
        return FORWARD_MPS, 0.0, "passage_straight"

    def status(self, now):
        leg = self.leg()
        return {"goal_id": self.goal_id, "leg": self.idx,
                "legs": None if self.legs is None else len(self.legs),
                "leg_info": None if leg is None else leg.describe(),
                "passage_state": self.ps_state if leg is not None and leg.kind == "passage" else None,
                "detour": self.detour_active, "detours": self.detours,
                "dev_m": None if self.last_dev is None else round(self.last_dev, 3),
                "live_empty_s": None if self.empty_since is None else round(now - self.empty_since, 2),
                "blocked_s": None if self.blocked_since is None else round(now - self.blocked_since, 2),
                "crossings": self.crossings, "retries": getattr(self, "retries", 0),
                "route_error": self.route_error}


class PacketEncoder(object):
    def __init__(self, clock=time.monotonic):
        self.session = os.urandom(4).hex()
        self.seq = 0
        self.clock = clock

    def encode(self, vx, wz, health, why):
        self.seq += 1
        why = (why or "none")[:32]
        return json.dumps({"v": 1, "session": self.session, "seq": self.seq,
                           "t": self.clock(), "vx": float(vx), "wz": float(wz),
                           "health": bool(health), "why": why},
                          allow_nan=False, separators=(",", ":")).encode("utf-8")
