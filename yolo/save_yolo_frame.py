#!/usr/bin/env python3

import rospy
import numpy as np
import cv2

from sensor_msgs.msg import Image

rospy.init_node("save_yolo_frame")

def callback(msg):
    try:
        if msg.encoding != "bgr8":
            rospy.logerr("Unexpected encoding: " + msg.encoding)
            return

        image = np.frombuffer(
            msg.data, dtype=np.uint8
        ).reshape((msg.height, msg.step // 3, 3))

        image = image[:, :msg.width, :]

        filename = "/home/bzo850/yolo_annotated_frame.png"

        if cv2.imwrite(filename, image):
            rospy.loginfo("Saved annotated YOLO frame: " + filename)
            rospy.signal_shutdown("Frame saved")
        else:
            rospy.logerr("Failed to save image")

    except Exception as e:
        rospy.logerr(str(e))

rospy.Subscriber(
    "/yolo/detections_image",
    Image,
    callback,
    queue_size=1
)

rospy.loginfo("Waiting for annotated YOLO image...")
rospy.spin()
