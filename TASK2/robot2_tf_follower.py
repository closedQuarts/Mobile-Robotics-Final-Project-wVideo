#!/usr/bin/env python3

import rospy
import tf
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
import math

class Robot2Follower:
    def __init__(self):
        rospy.init_node('robot2_tf_follower')
        ns = rospy.get_namespace()
        self.pub = rospy.Publisher(ns + 'cmd_vel', Twist, queue_size=10)
        self.listener = tf.TransformListener()
        self.obstacle = False

        self.laser_sub = rospy.Subscriber(ns + 'scan', LaserScan, self.laser_callback)

    def laser_callback(self, scan):
        front = min(min(scan.ranges[0:30] + scan.ranges[330:360]), 10)
        self.obstacle = front < 0.4

    def follow(self):
        rate = rospy.Rate(10.0)
        while not rospy.is_shutdown():
            if self.obstacle:
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = 0.3
                self.pub.publish(twist)
                rate.sleep()
                continue

            try:
                self.listener.waitForTransform(
                    rospy.get_namespace() + 'base_footprint',
                    '/robot_1/base_footprint',
                    rospy.Time(0),
                    rospy.Duration(3.0))

                (trans, rot) = self.listener.lookupTransform(
                    rospy.get_namespace() + 'base_footprint',
                    '/robot_1/base_footprint',
                    rospy.Time(0))

            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                continue

            angle = math.atan2(trans[1], trans[0])
            distance = math.sqrt(trans[0] ** 2 + trans[1] ** 2)

            cmd = Twist()
            cmd.angular.z = 0.5 * angle
            cmd.linear.x = min(0.1, distance)
            self.pub.publish(cmd)
            rate.sleep()

if __name__ == '__main__':
    follower = Robot2Follower()
    follower.follow()

