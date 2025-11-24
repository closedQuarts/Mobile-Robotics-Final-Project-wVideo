#!/usr/bin/env python3

import rospy
import tf
from nav_msgs.msg import Odometry

def odom_callback(msg):
    br = tf.TransformBroadcaster()
    pos = msg.pose.pose.position
    ori = msg.pose.pose.orientation
    br.sendTransform(
        (pos.x, pos.y, 0),
        (ori.x, ori.y, ori.z, ori.w),
        rospy.Time.now(),
        "robot_1/base_footprint",
        "world"
    )

if __name__ == '__main__':
    rospy.init_node('robot1_tf_broadcaster')
    rospy.Subscriber('/robot_1/odom', Odometry, odom_callback)
    rospy.spin()

