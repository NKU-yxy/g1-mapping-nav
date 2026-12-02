#!/usr/bin/env python3
"""Seed ICP from the pose saved with this map, while the robot is still at that pose."""
import argparse
import json
import math
from pathlib import Path

import rospy
from fastlio.srv import SlamReLoc
from tf.transformations import euler_from_quaternion


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="map.pcd and map_body_seed.json directory")
    args = parser.parse_args()
    directory = args.directory.expanduser().resolve()
    pcd = directory / "map.pcd"
    if not pcd.is_file():
        raise SystemExit(f"Missing {pcd}")
    pose = json.loads((directory / "map_body_seed.json").read_text())
    p, q = pose["position"], pose["quaternion"]
    if ((pose["frame"], pose["child_frame"]) != ("map", "body")
            or len(p) != 3 or len(q) != 4
            or not all(math.isfinite(v) for v in p + q)
            or abs(sum(v*v for v in q) - 1.0) > 0.01):
        raise SystemExit("Invalid saved map->body pose")

    rospy.init_node("wk_seed_saved_pose", anonymous=True)
    if not rospy.get_param("/localizer/exact_map_body_seed", False):
        raise SystemExit("Start WK with exact_map_body_seed:=true for this seed")
    rospy.wait_for_service("/slam_reloc", timeout=10)
    reply = rospy.ServiceProxy("/slam_reloc", SlamReLoc)(str(pcd), *p, *euler_from_quaternion(q))
    print(reply)
    if reply.status != 1:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
