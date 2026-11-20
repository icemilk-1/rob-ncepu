"""Optional helper: rebuild occupancy from exported keyframes and publish.

When rospy is available, publishes nav_msgs/OccupancyGrid on /projected_map and
sets /projected_map_content_revision + /projected_map_identity for the host UI.
Offline mode only rebuilds and writes a JSON summary.
"""
from __future__ import print_function

import argparse
import json
import os

try:
    from keyframe_occupancy_rebuild import KeyframeMapBuilder
except ImportError:
    from lite2_sim.hardware.keyframe_occupancy_rebuild import KeyframeMapBuilder  # type: ignore


def rebuild_from_path(path, resolution=0.05, max_range=12.0):
    with open(path, "r") as handle:
        payload = json.load(handle)
    rows = payload.get("keyframes") if isinstance(payload, dict) else payload
    builder = KeyframeMapBuilder.from_export(
        rows, resolution=resolution, max_range=max_range)
    grid = builder.rebuild()
    return builder, grid


def publish_ros(grid):
    import rospy
    from nav_msgs.msg import OccupancyGrid, MapMetaData
    from geometry_msgs.msg import Pose, Point, Quaternion
    from std_msgs.msg import Header

    rospy.init_node("keyframe_map_rebuild_publisher")
    publisher = rospy.Publisher("/projected_map", OccupancyGrid, latch=True, queue_size=1)
    rospy.set_param("/projected_map_content_revision", int(grid.content_revision))
    rospy.set_param("/projected_map_identity", str(grid.map_identity))
    message = OccupancyGrid()
    message.header = Header(stamp=rospy.Time.now(), frame_id="map")
    message.info = MapMetaData()
    message.info.resolution = float(grid.resolution)
    message.info.width = int(grid.width)
    message.info.height = int(grid.height)
    message.info.origin = Pose(
        position=Point(grid.origin_xy[0], grid.origin_xy[1], 0.0),
        orientation=Quaternion(0, 0, 0, 1),
    )
    message.data = grid.to_occupancy_int8()
    publisher.publish(message)
    rospy.loginfo("published rebuilt map %s rev=%s", grid.map_identity, grid.content_revision)
    rospy.spin()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--keyframes", required=True, help="JSON export of keyframes")
    parser.add_argument("--resolution", type=float, default=0.05)
    parser.add_argument("--max-range", type=float, default=12.0)
    parser.add_argument("--publish", action="store_true", help="Publish on ROS /projected_map")
    parser.add_argument("--out", help="Optional rebuild summary JSON")
    args = parser.parse_args(argv)
    builder, grid = rebuild_from_path(args.keyframes, args.resolution, args.max_range)
    summary = {
        "schema": "lite2-keyframe-rebuild-summary-v1",
        "map_identity": grid.map_identity,
        "content_revision": grid.content_revision,
        "width": grid.width,
        "height": grid.height,
        "resolution": grid.resolution,
        "origin_xy": list(grid.origin_xy),
        "keyframe_count": len(builder.export_keyframes()),
        "real_robot_validated": False,
    }
    if args.out:
        parent = os.path.dirname(os.path.abspath(args.out))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(args.out, "w") as handle:
            json.dump(summary, handle, indent=2, sort_keys=True)
            handle.write("\n")
    if args.publish:
        publish_ros(grid)
    else:
        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
