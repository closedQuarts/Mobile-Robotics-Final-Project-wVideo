#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist

def move_robot():
    rospy.init_node('robot1_mover')
    robot_name = rospy.get_namespace().strip("/") or "robot_1"
    pub = rospy.Publisher(f'/{robot_name}/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(10)

    twist = Twist()
    twist.linear.x = 0.3
    twist.angular.z = 0.2

    while not rospy.is_shutdown():
        pub.publish(twist)
        rate.sleep()

if __name__ == '__main__':
    move_robot()

