#!/usr/bin/env python
"""Forward unique consecutive lidar scans, preserving acquisition timestamps."""
from __future__ import print_function
from struct import Struct


class StampFilter(object):
    def __init__(self):
        self.previous = None
        self.received = 0
        self.forwarded = 0

    def accept(self, stamp_ns):
        self.received += 1
        duplicate = stamp_ns != 0 and stamp_ns == self.previous
        self.previous = stamp_ns
        if not duplicate:
            self.forwarded += 1
        return not duplicate


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2

    class SerializedCloud(rospy.AnyMsg):
        # Negotiate PointCloud2, then relay the original bytes (including header.seq).
        _type = PointCloud2._type
        _md5sum = PointCloud2._md5sum
        _full_text = PointCloud2._full_text

    rospy.init_node("lidar_stamp_dedup")
    publisher = rospy.Publisher("~output", PointCloud2, queue_size=2)
    stamps = StampFilter()
    stamp_fields = Struct("<II")

    def forward(cloud):
        # The serialized ROS1 Header starts with uint32 seq, sec, nsec.
        sec, nsec = stamp_fields.unpack_from(cloud._buff, 4)
        if stamps.accept(sec * 1000000000 + nsec):
            publisher.publish(cloud)
        rospy.loginfo_throttle(30, "lidar stamps received=%d forwarded=%d duplicates=%d",
                               stamps.received, stamps.forwarded,
                               stamps.received - stamps.forwarded)

    rospy.Subscriber("~input", SerializedCloud, forward, queue_size=4, buff_size=4 << 20)
    rospy.spin()


if __name__ == "__main__":
    main()
