#!/usr/bin/env python3

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import torch

class FireNavigation:
    def __init__(self):
        rospy.init_node('fire_navigation', anonymous=True)
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.image_sub = rospy.Subscriber('/camera/image_raw', Image, self.image_callback)
        self.bridge = CvBridge()
        self.model = self.load_yolov8_model()
        self.moving = False

    def load_yolov8_model(self):
        # Load a pre-trained YOLOv8 model for fire detection
        return torch.hub.load('ultralytics/yolov8', 'yolov8n')

    def image_callback(self, msg):
        try:
            # Convert ROS image to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            rospy.logerr(f"Error converting image: {e}")
            return

        # Perform fire detection using YOLOv8
        results = self.model(cv_image)
        detections = results.xyxy[0].cpu().numpy()  # Get bounding boxes

        if len(detections) > 0:
            # Fire detected
            rospy.loginfo("🔥 Fire detected!")
            self.move_towards_fire()
        else:
            # No fire detected
            rospy.loginfo("🔍 No fire detected.")
            self.stop_robot()

    def move_towards_fire(self):
        if not self.moving:
            twist = Twist()
            twist.linear.x = 0.5  # Move forward
            self.cmd_vel_pub.publish(twist)
            self.moving = True

    def stop_robot(self):
        twist = Twist()
        twist.linear.x = 0.0  # Stop moving
        self.cmd_vel_pub.publish(twist)
        self.moving = False

if __name__ == '__main__':
    try:
        FireNavigation()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass