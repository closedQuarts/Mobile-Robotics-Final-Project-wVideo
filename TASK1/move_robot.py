#!/usr/bin/env python3

import sys
import rospy
import math
import random
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from beginner_tutorials.srv import DetermineSettings
from beginner_tutorials.msg import AwardsPosition

robot_index = int(sys.argv[1])
robot_label = f"robot_{robot_index}"
robot_role = 1 if robot_index == 0 else 2

collision_flag = False
travel_complete = False
linear_vel = 0.0
angular_vel = 0.0
award_positions_x = []
award_positions_y = []
movement_cmd = Twist()

def lidar_handler(scan_msg):
    global collision_flag, movement_cmd, travel_complete, linear_vel

    obstacle_found = False
    check_range_min = 120
    check_range_max = 150
    distance_threshold = 0.5 if robot_label == "robot_0" else 1.0

    for i in range(check_range_min, check_range_max + 1):
        if scan_msg.ranges[i] < distance_threshold:
            obstacle_found = True
            break

    if obstacle_found:
        movement_cmd.linear.x = 0.0
        movement_cmd.angular.z = 0.0
        travel_complete = True
    else:
        if not travel_complete:
            movement_cmd.linear.x = linear_vel
            movement_cmd.angular.z = 0.0

    pub_velocity.publish(movement_cmd)


def odometry_handler(odom_msg):
    global robot0_initial_location
    if robot_label == "robot_0":
        robot0_initial_location = (
            odom_msg.pose.pose.position.x,
            odom_msg.pose.pose.position.y
        )

def awards_receiver(msg):
    rospy.loginfo(f"[{robot_label}] Awards received:")
    for x, y in zip(msg.award_x, msg.award_y):
        print(f" -> Award at ({x:.2f}, {y:.2f})")

def drive_forward(distance_m, speed_mps):
    move_cmd = Twist()
    move_cmd.linear.x = speed_mps
    move_cmd.angular.z = 0.0

    t0 = rospy.Time.now().to_sec()
    distance_covered = 0.0
    r = rospy.Rate(1000)

    while distance_covered < distance_m:
        pub_velocity.publish(move_cmd)
        t1 = rospy.Time.now().to_sec()
        distance_covered = speed_mps * (t1 - t0)
        r.sleep()

    move_cmd.linear.x = 0.0
    pub_velocity.publish(move_cmd)


def execute_rotation(speed_deg, angle_deg, clockwise):
    turn_cmd = Twist()
    speed_rad = math.radians(speed_deg)
    turn_cmd.angular.z = -abs(speed_rad) if clockwise else abs(speed_rad)

    t0 = rospy.Time.now().to_sec()
    rotated_angle = 0.0
    target_angle = math.radians(angle_deg)

    while rotated_angle < target_angle:
        pub_velocity.publish(turn_cmd)
        t1 = rospy.Time.now().to_sec()
        rotated_angle = speed_rad * (t1 - t0)

    turn_cmd.angular.z = 0.0
    pub_velocity.publish(turn_cmd)


def go_to_position(goal_x, goal_y):
    while True:
        odom_msg = rospy.wait_for_message(robot_label + "/base_pose_ground_truth", Odometry)
        current_x = odom_msg.pose.pose.position.x
        current_y = odom_msg.pose.pose.position.y

        distance = math.hypot(goal_x - current_x, goal_y - current_y)
        if distance < 0.2:
            break

        desired_theta = math.atan2(goal_y - current_y, goal_x - current_x)
        quaternion = odom_msg.pose.pose.orientation
        yaw = 2 * math.atan2(quaternion.z, quaternion.w)
        heading_error = desired_theta - yaw

        while heading_error > math.pi:
            heading_error -= 2 * math.pi
        while heading_error < -math.pi:
            heading_error += 2 * math.pi

        cmd = Twist()
        cmd.linear.x = linear_vel * math.cos(heading_error)
        cmd.angular.z = heading_error * 1.0
        pub_velocity.publish(cmd)
        rospy.sleep(0.1)

    pub_velocity.publish(Twist())
    rospy.loginfo(f"[{robot_label}] Arrived at target point ({goal_x:.2f}, {goal_y:.2f})")


def broadcast_awards():
    award_msg = AwardsPosition()
    award_msg.award_x = award_positions_x
    award_msg.award_y = award_positions_y
    pub_awards.publish(award_msg)
    rospy.loginfo(f"[{robot_label}] Published awards positions.")

if __name__ == "__main__":
    rospy.init_node("robot_motion_node", anonymous=True)

    pub_velocity = rospy.Publisher(robot_label + "/cmd_vel", Twist, queue_size=10)
    sub_scan = rospy.Subscriber(robot_label + "/base_scan", LaserScan, lidar_handler)

    if robot_label == "robot_1":
        sub_odom = rospy.Subscriber("robot_0/base_pose_ground_truth", Odometry, odometry_handler)
    else:
        sub_odom = rospy.Subscriber(robot_label + "/base_pose_ground_truth", Odometry, odometry_handler)

    pub_awards = rospy.Publisher("/award_positions", AwardsPosition, queue_size=10)
    sub_awards = rospy.Subscriber("/award_positions", AwardsPosition, awards_receiver)

    if robot_label == "robot_0":
        rospy.loginfo(f"[{robot_label}] Waiting to record initial odometry...")
        odom_msg = rospy.wait_for_message(robot_label + "/base_pose_ground_truth", Odometry)
        robot0_initial_location = (
            odom_msg.pose.pose.position.x,
            odom_msg.pose.pose.position.y
        )
        rospy.set_param("/robot0_start_x", robot0_initial_location[0])
        rospy.set_param("/robot0_start_y", robot0_initial_location[1])
        rospy.loginfo(f"[{robot_label}] Initial position saved as {robot0_initial_location}")

    motion_param = rospy.get_param("/motion")
    step_distance = motion_param['R']

    max_awards = 4 if robot_role == 1 else 3

    rospy.wait_for_service("DetermineSettings")
    service_call = rospy.ServiceProxy("DetermineSettings", DetermineSettings)
    srv_response = service_call(robot_role, max_awards)

    linear_vel = srv_response.speed.linear.x
    angular_vel = srv_response.speed.angular.z
    award_total = srv_response.awardCount

    rospy.loginfo(f"[{robot_label}] Speed: {linear_vel} m/s, Awards: {award_total}")

    for _ in range(award_total):
        award_positions_x.append(random.uniform(-7.0, 7.0))
        award_positions_y.append(random.uniform(-7.0, 7.0))

    turns_needed = 6 if robot_role == 1 else 3
    rotation_dir = -1 if robot_label == "robot_0" else 1
    completed_turns = 0

    while completed_turns < turns_needed:
        while not travel_complete:
            pass

        execute_rotation(10.0, 90, rotation_dir < 0)
        drive_forward(step_distance, linear_vel)
        execute_rotation(10.0, 90, rotation_dir < 0)

        rotation_dir *= -1
        completed_turns += 1
        travel_complete = False

    sub_scan.unregister()
    rospy.loginfo(f"[{robot_label}] Finished patrol. LIDAR subscriber stopped.")

    broadcast_awards()

    if robot_label == "robot_1":
        rospy.sleep(2.0)
        if rospy.has_param("/robot0_start_x"):
            goal_x = rospy.get_param("/robot0_start_x")
            goal_y = rospy.get_param("/robot0_start_y")
            rospy.loginfo(f"[{robot_label}] Heading to robot_0 start at ({goal_x:.2f}, {goal_y:.2f})")
            go_to_position(goal_x, goal_y)
        else:
            rospy.logwarn(f"[{robot_label}] Could not find robot_0 initial position!")

    sub_odom.unregister()
    sub_awards.unregister()

