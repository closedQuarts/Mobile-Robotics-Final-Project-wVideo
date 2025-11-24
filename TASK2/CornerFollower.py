#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class CornerFollower:
    def __init__(self):
        rospy.init_node('corner_follower', anonymous=True)

        ns = rospy.get_namespace()
        self.cmd_vel_pub = rospy.Publisher(ns + 'cmd_vel', Twist, queue_size=10)
        self.laser_sub = rospy.Subscriber(ns + 'scan', LaserScan, self.laser_callback)

        self.twist = Twist()

        self.wall_distance = 0.5
        self.turn_speed = 0.15         # daha düşük açısal hız
        self.forward_speed = 0.25      # daha düşük lineer hız

    def laser_callback(self, data):
        front = min(min(data.ranges[0:30] + data.ranges[330:360]), 10)
        left = min(data.ranges[70:110])
        right = min(data.ranges[250:290])

        if front < self.wall_distance:
            self.twist.linear.x = 0.0
            self.twist.angular.z = self.turn_speed
        elif left > self.wall_distance:
            self.twist.linear.x = self.forward_speed
            self.twist.angular.z = -self.turn_speed
        else:
            self.twist.linear.x = self.forward_speed
            self.twist.angular.z = 0.0

        self.cmd_vel_pub.publish(self.twist)

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        corner_follower = CornerFollower()
        corner_follower.run()
    except rospy.ROSInterruptException:
        pass

