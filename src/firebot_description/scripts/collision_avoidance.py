#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class CollisionAvoidanceBot:
    def __init__(self):
        rospy.init_node("collision_avoidance_bot", anonymous=True)

        # Publisher to control the robot's velocity
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        
        # Subscriber to LiDAR data
        rospy.Subscriber("/scan", LaserScan, self.lidar_callback)

        # Initialize movement command
        self.move_cmd = Twist()
        self.rate = rospy.Rate(10)  # 10 Hz

    def lidar_callback(self, data):
        # Get front laser scan readings
        min_range = min(min(data.ranges[0:30]), min(data.ranges[-30:]))  # Front obstacle distance
        left_range = min(data.ranges[60:120])  # Left side
        right_range = min(data.ranges[-120:-60])  # Right side

        safe_distance = 0.5  # Minimum safe distance to obstacles

        if min_range < safe_distance:  # Obstacle ahead
            self.move_cmd.linear.x = 0  # Stop
            if left_range > right_range:
                self.move_cmd.angular.z = 0.5  # Turn left
            else:
                self.move_cmd.angular.z = -0.5  # Turn right
        else:
            self.move_cmd.linear.x = 0.3  # Move forward
            self.move_cmd.angular.z = 0  # Go straight

        self.cmd_vel_pub.publish(self.move_cmd)

    def run(self):
        while not rospy.is_shutdown():
            self.rate.sleep()

if __name__ == "__main__":
    bot = CollisionAvoidanceBot()
    bot.run()
