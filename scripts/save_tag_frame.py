#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
from sensor_msgs.msg import Image

rospy.init_node("save_tag_frame")

def callback(msg):
    try:
        image = np.frombuffer(
            msg.data, dtype=np.uint8
        ).reshape((msg.height, msg.step // 3, 3))

        image = image[:, :msg.width, :]

        if msg.encoding == "rgb8":
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        elif msg.encoding != "bgr8":
            rospy.logerr("Unsupported encoding: " + msg.encoding)
            return

        filename = "/home/bzo850/apriltag_annotated_frame.png"

        if cv2.imwrite(filename, image):
            rospy.loginfo("Saved AprilTag image: " + filename)
            rospy.signal_shutdown("Frame saved")

    except Exception as e:
        rospy.logerr(str(e))

rospy.Subscriber(
    "/tag_detections_image",
    Image,
    callback,
    queue_size=1
)

rospy.loginfo("Waiting for AprilTag annotated image...")
rospy.spin()
