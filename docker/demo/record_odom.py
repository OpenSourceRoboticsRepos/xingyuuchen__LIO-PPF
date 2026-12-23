#!/usr/bin/env python3
"""Write the LIO-SAM mapping odometry to a TUM trajectory file."""
import sys

import rospy
from nav_msgs.msg import Odometry


def main():
    with open(sys.argv[1], "w", encoding="ascii") as out:

        def callback(msg):
            pos, quat = msg.pose.pose.position, msg.pose.pose.orientation
            out.write("%.6f %.6f %.6f %.6f %.8f %.8f %.8f %.8f\n" % (
                msg.header.stamp.to_sec(), pos.x, pos.y, pos.z,
                quat.x, quat.y, quat.z, quat.w))
            out.flush()

        rospy.init_node("record_odom")
        rospy.Subscriber("/lio_sam/mapping/odometry", Odometry, callback, queue_size=1000)
        rospy.spin()


if __name__ == "__main__":
    main()
