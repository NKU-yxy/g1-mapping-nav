#!/usr/bin/env python3
"""Save a new WK PCD + 2D map pair after the protected robot has stopped."""
import argparse
import json
import math
from pathlib import Path
import re
import subprocess

import rospy
from fastlio.srv import SaveMap
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="new directory for map.pcd, map.pgm and map.yaml")
    parser.add_argument("--capture-pose", action="store_true", help="record map->body for immediate, stationary relocalization")
    args = parser.parse_args()
    pose = None
    if args.capture_pose:
        import tf2_ros
        rospy.init_node("wk_save_map_pose", anonymous=True)
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer)
        t = buffer.lookup_transform("map", "body", rospy.Time(0), rospy.Duration(5)).transform
        p, q = t.translation, t.rotation
        pose = {"frame": "map", "child_frame": "body",
                "position": [p.x, p.y, p.z], "quaternion": [q.x, q.y, q.z, q.w]}
    dest = args.directory.expanduser().resolve()
    dest.mkdir(parents=True, exist_ok=False)
    pcd = dest / "map.pcd"
    base = dest / "map"
    rospy.wait_for_service("/save_map", timeout=10)
    result = rospy.ServiceProxy("/save_map", SaveMap)(str(pcd), 0.05)
    if result.status != 1:
        raise SystemExit(result.message)
    with pcd.open("rb") as f:
        header = f.read(1024).split(b"\nDATA", 1)[0]
    if not re.search(rb"(?m)^POINTS [1-9][0-9]*$", header):
        raise SystemExit(f"No points in {pcd}")
    subprocess.run(
        ["rosrun", "map_server", "map_saver", "map:=/projected_map", "-f", str(base)],
        timeout=20, check=True,
    )

    # OctoMap's grid is axis-aligned but the Noetic publisher can leave its
    # quaternion all zeros. map_saver then writes a NaN yaw. Make it explicit.
    grid_yaml = base.with_suffix(".yaml")
    grid = yaml.safe_load(grid_yaml.read_text())
    x, y, yaw = grid["origin"]
    yaw = float(yaw)
    if not (math.isfinite(x) and math.isfinite(y)):
        raise SystemExit(f"Invalid grid origin in {grid_yaml}")
    if math.isnan(yaw):
        grid["origin"] = [x, y, 0.0]
    elif not math.isfinite(yaw):
        raise SystemExit(f"Invalid grid yaw in {grid_yaml}")
    grid["image"] = base.with_suffix(".pgm").name
    grid_yaml.write_text(yaml.safe_dump(grid, sort_keys=False))
    if pose is not None:
        (dest / "map_body_seed.json").write_text(json.dumps(pose, indent=2) + "\n")
    print(f"Saved {pcd} and {grid_yaml}")


if __name__ == "__main__":
    main()
