#!/usr/bin/env python3
"""Check a map bundle + route before it is frozen for patrol (offline, laptop or PC2).

    python3 tools/route_lint.py ~/wk_maps/my_room            # report only
    python3 tools/route_lint.py ~/wk_maps/my_room --freeze   # report, then write
                                                                    # MANIFEST.sha256, make read-only
    python3 tools/route_lint.py ~/wk_maps/my_room --verify   # frozen files unchanged?

Checks (errors block --freeze, warnings do not):
  - route.yaml parses (patrol_core.parse_route); bundle files present; map.yaml points at map.pgm
  - map_body_seed.json is valid and matches the route's start mark: wk_hiking_nav.launch sets
    base_link = body rotated pi about x with zero translation, so the seed's x, y and heading
    ARE the start mark's (info prints the start line to paste into route.yaml)
  - every waypoint: inside the map, on a free cell, >= --side-clear m from occupied cells all
    round (in-place turns sweep ~0.4 m), >= --unknown-clear m from unknown cells (WK plans
    unknown as FREE), and a free box --ahead-clear m long x 0.35 m half-width beyond the goal
    along the approach direction (the bridge's 0.6 m stop zone otherwise holds the robot short
    of a goal it approaches head-on; corridors 1.55 m wide only allow ~0.77 m all round)
  - every leg start -> wp1 -> ... -> wpN -> start is plannable on the static map
    (A* stand-in from tools/nav_sim.py, NOT the real global_planner: confirm on PC2) and its
    path crosses no unknown cell
"""
import argparse
import json
import math
import os
import stat
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [HERE, os.path.join(HERE, "tools")]

import yaml  # noqa: E402
from nav_sim import INFLATION_M, Grid, parse_pgm  # noqa: E402
from patrol_core import (BUNDLE_FILES, MANIFEST, RouteError, load_route,  # noqa: E402
                         verify_manifest, write_manifest)


def yaw_of_quat(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class MapCheck(object):
    """Grid (occupied, distance field) + unknown cells, map_server trinary semantics."""

    def __init__(self, yaml_path):
        # PyYAML, not nav_sim.parse_yaml: save_room_map.py writes block lists (origin:\n- x).
        with open(yaml_path) as fh:
            meta = yaml.safe_load(fh)
        image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), str(meta["image"]))
        with open(image, "rb") as fh:
            w, h, maxval, px = parse_pgm(fh.read())
        negate = int(meta.get("negate", 0)) == 1
        occ_t, free_t = float(meta.get("occupied_thresh", 0.65)), float(meta.get("free_thresh", 0.196))
        grid = object.__new__(Grid)          # same fields as Grid.__init__
        grid.w, grid.h, grid.res = w, h, float(meta["resolution"])
        grid.ox, grid.oy = float(meta["origin"][0]), float(meta["origin"][1])
        grid.occ, unknown = bytearray(w * h), bytearray(w * h)
        for i, v in enumerate(px):
            p = v / maxval if negate else (maxval - v) / maxval
            grid.occ[i] = 1 if p > occ_t else 0
            unknown[i] = 1 if free_t <= p <= occ_t else 0
        grid.dist = grid._distance_field(INFLATION_M + 0.2)
        self.grid, self.unknown = grid, unknown
        shadow = object.__new__(Grid)
        shadow.w, shadow.h, shadow.res = self.grid.w, self.grid.h, self.grid.res
        shadow.occ = unknown
        self.unknown_dist = shadow._distance_field(1.0)

    def point(self, x, y):
        """(cell, occupied, unknown, clearance_m, unknown_clearance_m) or None outside the map."""
        i = self.grid.cell(x, y)
        if i is None:
            return None
        return i, bool(self.grid.occ[i]), bool(self.unknown[i]), self.grid.dist[i], self.unknown_dist[i]


def ahead_free(mc, goal, heading, half_width=0.35, max_len=1.5):
    """Free length (m) of a half_width box beyond goal along heading, up to max_len."""
    step = mc.grid.res / 2.0
    ca, sa = math.cos(heading), math.sin(heading)
    d = 0.0
    while d < max_len:
        d += step
        w = -half_width
        while w <= half_width + 1e-9:
            x, y = goal[0] + d * ca - w * sa, goal[1] + d * sa + w * ca
            i = mc.grid.cell(x, y)
            if i is None or mc.grid.occ[i]:
                return d - step
            w += step
    return max_len


def approach_heading(path, back_m=0.5):
    """Direction of travel over the last back_m of a path."""
    gx, gy = path[-1]
    run = 0.0
    for (x0, y0), (x1, y1) in zip(reversed(path[:-1]), reversed(path[1:])):
        run += math.hypot(x1 - x0, y1 - y0)
        if run >= back_m:
            return math.atan2(gy - y0, gx - x0)
    x0, y0 = path[0]
    return math.atan2(gy - y0, gx - x0)


def lint(bundle, side_clear=0.5, ahead_clear=0.7, unknown_clear=0.5, seed_tol_m=0.3, seed_yaw_tol_deg=10.0):
    errors, warnings, info = [], [], []
    for name in BUNDLE_FILES:
        if not os.path.isfile(os.path.join(bundle, name)):
            errors.append("missing " + name)
    if errors:
        return errors, warnings, info
    try:
        route = load_route(os.path.join(bundle, "route.yaml"))
    except (RouteError, ValueError, OSError) as exc:
        return ["route.yaml: %s" % exc], warnings, info
    with open(os.path.join(bundle, "map.yaml")) as fh:
        meta = yaml.safe_load(fh)
    if str(meta.get("image")) != "map.pgm":
        errors.append("map.yaml image must be map.pgm (got %r)" % meta.get("image"))
        return errors, warnings, info
    mc = MapCheck(os.path.join(bundle, "map.yaml"))

    # seed vs start mark
    try:
        with open(os.path.join(bundle, "map_body_seed.json")) as fh:
            seed = json.load(fh)
        p, q = seed["position"], seed["quaternion"]
        if (seed.get("frame"), seed.get("child_frame")) != ("map", "body") or len(p) != 3 or len(q) != 4 \
                or not all(math.isfinite(v) for v in list(p) + list(q)) or abs(sum(v * v for v in q) - 1) > 0.01:
            raise ValueError("bad frames/position/quaternion")
        d = math.hypot(p[0] - route.start.x, p[1] - route.start.y)
        dyaw = abs(math.degrees(wrap(yaw_of_quat(q) - route.start.yaw)))
        info.append("seed vs start mark: %.2f m, %.1f deg" % (d, dyaw))
        info.append("start line from the seed: start: {x: %.3f, y: %.3f, yaw_deg: %.1f}"
                    % (p[0], p[1], math.degrees(yaw_of_quat(q))))
        if d > seed_tol_m:
            errors.append("seed is %.2f m from the start mark (> %.2f): wrong start or wrong seed" % (d, seed_tol_m))
        elif d > 0.15:
            warnings.append("seed is %.2f m from the start mark: paste the start line printed above" % d)
        if dyaw > seed_yaw_tol_deg:
            errors.append("seed yaw differs from start yaw_deg by %.1f deg" % dyaw)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        errors.append("map_body_seed.json: %s" % exc)

    # points
    named = [route.start] + route.waypoints
    for k, wp in enumerate(named):
        label = "start" if k == 0 else "%s (#%d)" % (wp.name, k)
        need = side_clear
        pt = mc.point(wp.x, wp.y)
        if pt is None:
            errors.append("%s at (%.2f, %.2f) is outside the map" % (label, wp.x, wp.y))
            continue
        _i, occ, unk, clear, uclear = pt
        if occ:
            errors.append("%s is on an occupied cell" % label)
        elif unk:
            errors.append("%s is on an unknown cell" % label)
        else:
            if clear < need:
                errors.append("%s is %.2f m from an obstacle (need >= %.2f)" % (label, clear, need))
            if uclear < unknown_clear:
                errors.append("%s is %.2f m from unknown space (need >= %.2f)" % (label, uclear, unknown_clear))
        if k and wp.yaw is None:
            warnings.append("%s has no yaw_deg: the robot will face its arrival direction" % label)

    # legs
    stops = [route.start] + route.waypoints + [route.start]
    total = 0.0
    for a, b in zip(stops, stops[1:]):
        label = "%s -> %s" % (a.name, b.name)
        path = mc.grid.plan((a.x, a.y), (b.x, b.y))
        if not path:
            errors.append("leg %s: no path on the static map" % label)
            continue
        if len(path) >= 2 and math.hypot(b.x - a.x, b.y - a.y) > 0.3:
            free = ahead_free(mc, path[-1], approach_heading(path))
            if free < 0.6:
                errors.append("%s: only %.2f m free beyond the goal along the approach (stop zone 0.6 m): "
                              "move it back or approach from another side" % (b.name, free))
            elif free < ahead_clear:
                warnings.append("%s: %.2f m free beyond the goal along the approach (< %.2f)"
                                % (b.name, free, ahead_clear))
        length = sum(math.hypot(q2[0] - q1[0], q2[1] - q1[1]) for q1, q2 in zip(path, path[1:]))
        total += length
        unknown_hits = 0
        min_clear = float("inf")
        for x, y in path[1:-1]:
            pt = mc.point(x, y)
            if pt is None:
                continue
            unknown_hits += pt[2]
            min_clear = min(min_clear, pt[3])
        if unknown_hits:
            errors.append("leg %s crosses %d unknown cells (paint them black or white)" % (label, unknown_hits))
        info.append("leg %-28s %5.2f m, min clearance %.2f m" % (label, length, min_clear))
        if min_clear < 0.45:
            warnings.append("leg %s passes %.2f m from an obstacle: the 0.6 m stop zone may hold or detour"
                            % (label, min_clear))
    info.append("route total %.1f m (about %.0f s at 0.5 m/s, plus turns and settles)" % (total, total / 0.5))
    return errors, warnings, info


def freeze(bundle):
    lines = write_manifest(bundle)
    for name in BUNDLE_FILES + (MANIFEST,):
        path = os.path.join(bundle, name)
        os.chmod(path, os.stat(path).st_mode & ~(stat.S_IWUSR | stat.S_IWGRP | stat.S_IWOTH))
    return lines


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bundle")
    ap.add_argument("--freeze", action="store_true", help="write MANIFEST.sha256 and make the files read-only")
    ap.add_argument("--verify", action="store_true", help="only check the frozen manifest")
    ap.add_argument("--side-clear", type=float, default=0.5)
    ap.add_argument("--ahead-clear", type=float, default=0.7)
    ap.add_argument("--unknown-clear", type=float, default=0.5)
    args = ap.parse_args(argv)
    bundle = os.path.abspath(os.path.expanduser(args.bundle))
    if args.verify:
        problems = verify_manifest(bundle)
        for p in problems:
            print("ERROR  " + p)
        print("frozen bundle OK" if not problems else "frozen bundle NOT OK")
        return 0 if not problems else 1
    errors, warnings, info = lint(bundle, side_clear=args.side_clear, ahead_clear=args.ahead_clear,
                                   unknown_clear=args.unknown_clear)
    for line in info:
        print("info   " + line)
    for line in warnings:
        print("WARN   " + line)
    for line in errors:
        print("ERROR  " + line)
    if errors:
        print("%d error(s): not frozen" % len(errors))
        return 1
    if args.freeze:
        if os.path.isfile(os.path.join(bundle, MANIFEST)):
            print("already frozen (%s exists); make a new bundle directory to change it" % MANIFEST)
            return 1
        for line in freeze(bundle):
            print("frozen " + line)
    print("lint OK" + (" and frozen" if args.freeze else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
