#!/usr/bin/env python3
"""Finds fire in the camera image with a YOLOv8 model trained on fire."""

import math

import rospy
from cv_bridge import CvBridge
from firebot_control.msg import FireDetection
from sensor_msgs.msg import CameraInfo, Image
from ultralytics import YOLO


class FireDetector:
    def __init__(self):
        self.bridge = CvBridge()
        self.model = YOLO(rospy.get_param("~weights"))
        self.min_confidence = rospy.get_param("~min_confidence", 0.5)

        # Size of the fire, used to judge its distance
        self.fire_width = rospy.get_param("~fire_width", 0.58)
        self.fire_height = rospy.get_param("~fire_height", 0.62)

        # Only classes named "fire" count, so a general model finds nothing
        self.fire_classes = [i for i, n in self.model.names.items() if n.lower() == "fire"]
        if not self.fire_classes:
            raise ValueError("these weights have no 'fire' class: %s" % list(self.model.names.values()))

        info = rospy.wait_for_message("/camera/camera_info", CameraInfo)
        self.fx, self.cx = info.K[0], info.K[2]

        self.pub = rospy.Publisher("/firebot/fire_detection", FireDetection, queue_size=1)
        self.image_pub = rospy.Publisher("/firebot/detections_image", Image, queue_size=1)
        rospy.Subscriber("/camera/image_raw", Image, self.on_image, queue_size=1, buff_size=2 ** 22)
        rospy.loginfo("Fire detector ready")

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        result = self.model.predict(
            frame, conf=self.min_confidence, classes=self.fire_classes, verbose=False)[0]

        out = FireDetection(header=msg.header)
        if len(result.boxes):
            best = max(result.boxes, key=lambda b: float(b.conf))
            x1, y1, x2, y2 = best.xyxy[0].tolist()
            out.found = True
            out.confidence = float(best.conf)
            out.bearing = math.atan2(self.cx - (x1 + x2) / 2, self.fx)
            # If part of the fire is hidden, the larger estimate is the wrong one
            out.range = min(self.fx * self.fire_width / (x2 - x1),
                            self.fx * self.fire_height / (y2 - y1))
        self.pub.publish(out)

        if self.image_pub.get_num_connections():
            image = self.bridge.cv2_to_imgmsg(result.plot(), "bgr8")
            image.header = msg.header
            self.image_pub.publish(image)


if __name__ == "__main__":
    rospy.init_node("fire_detector")
    try:
        FireDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
