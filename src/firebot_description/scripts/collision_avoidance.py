#!/usr/bin/env python3
"""Simple wandering without a map: drive forward, turn away from obstacles.

Not used by the mission. Run it on its own to check the drive and the LiDAR.
"""

import numpy as np
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class CollisionAvoidanceBot:
    def __init__(self):
        self.safe_distance = rospy.get_param("~safe_distance", 0.7)
        self.turn = 0.0
        self.cmd_vel_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self.lidar_callback)

    def lidar_callback(self, scan):
        ranges = np.minimum(np.array(scan.ranges), scan.range_max)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment

        def nearest(low, high):
            return ranges[(angles >= low) & (angles <= high)].min()

        cmd = Twist()
        if nearest(-0.7, 0.7) < self.safe_distance:
            # Keep turning the same way until the path is clear
            if not self.turn:
                self.turn = 0.5 if nearest(0.7, 1.5) > nearest(-1.5, -0.7) else -0.5
            cmd.angular.z = self.turn
        else:
            self.turn = 0.0
            cmd.linear.x = 0.3
        self.cmd_vel_pub.publish(cmd)


if __name__ == "__main__":
    rospy.init_node("collision_avoidance_bot")
    CollisionAvoidanceBot()
    rospy.spin()
