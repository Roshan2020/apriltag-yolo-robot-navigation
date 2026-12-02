#!/usr/bin/env python3

import os
import json
import cv2
import rospy
import numpy as np

from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String


class YOLOCameraNode:

    def __init__(self):
        rospy.init_node("yolo_camera_node")

        base = os.path.expanduser(
            "~/catkin_ws/src/hw3_apriltag/yolo/models"
        )

        cfg = os.path.join(base, "yolov3-tiny.cfg")
        weights = os.path.join(base, "yolov3-tiny.weights")
        names_file = os.path.join(base, "coco.names")

        with open(names_file, "r") as f:
            self.classes = [line.strip() for line in f.readlines()]

        rospy.loginfo("Loading YOLOv3-tiny...")
        self.net = cv2.dnn.readNetFromDarknet(cfg, weights)
        self.net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
        self.net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

        layer_names = self.net.getLayerNames()
        output_indices = self.net.getUnconnectedOutLayers().flatten()
        self.output_layers = [layer_names[i - 1] for i in output_indices]

        self.bridge = CvBridge()
        self.confidence_threshold = 0.35
        self.nms_threshold = 0.40

        self.image_pub = rospy.Publisher(
            "/yolo/detections_image", Image, queue_size=1
        )
        self.detection_pub = rospy.Publisher(
            "/yolo/detections", String, queue_size=1
        )

        self.image_sub = rospy.Subscriber(
            "/camera/rgb/image_raw",
            Image,
            self.image_callback,
            queue_size=1,
            buff_size=2**24
        )

        rospy.loginfo(
            "YOLO ready | classes=%d | outputs=%s",
            len(self.classes), self.output_layers
        )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding="bgr8"
            )

            height, width = frame.shape[:2]

            blob = cv2.dnn.blobFromImage(
                frame,
                scalefactor=1.0 / 255.0,
                size=(416, 416),
                swapRB=True,
                crop=False
            )

            self.net.setInput(blob)
            outputs = self.net.forward(self.output_layers)

            boxes = []
            confidences = []
            class_ids = []

            for output in outputs:
                for detection in output:
                    scores = detection[5:]
                    class_id = int(np.argmax(scores))
                    confidence = float(scores[class_id])

                    if confidence < self.confidence_threshold:
                        continue

                    center_x = int(detection[0] * width)
                    center_y = int(detection[1] * height)
                    box_width = int(detection[2] * width)
                    box_height = int(detection[3] * height)

                    x = int(center_x - box_width / 2)
                    y = int(center_y - box_height / 2)

                    boxes.append([x, y, box_width, box_height])
                    confidences.append(confidence)
                    class_ids.append(class_id)

            indices = cv2.dnn.NMSBoxes(
                boxes,
                confidences,
                self.confidence_threshold,
                self.nms_threshold
            )

            detections = []

            if len(indices) > 0:
                for index in np.array(indices).flatten():
                    x, y, w, h = boxes[index]
                    class_id = class_ids[index]
                    confidence = confidences[index]

                    x = max(0, x)
                    y = max(0, y)
                    w = min(w, width - x)
                    h = min(h, height - y)

                    cx = x + w // 2
                    cy = y + h // 2
                    label = self.classes[class_id]

                    detections.append({
                        "class": label,
                        "confidence": round(confidence, 3),
                        "bbox": [x, y, w, h],
                        "centroid": [cx, cy]
                    })

                    cv2.rectangle(
                        frame, (x, y), (x + w, y + h),
                        (0, 255, 0), 2
                    )
                    cv2.circle(
                        frame, (cx, cy), 4, (0, 0, 255), -1
                    )
                    cv2.putText(
                        frame,
                        "{} {:.2f}".format(label, confidence),
                        (x, max(20, y - 7)),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        2
                    )

            self.detection_pub.publish(
                String(data=json.dumps(detections))
            )

            output_msg = self.bridge.cv2_to_imgmsg(
                frame, encoding="bgr8"
            )
            output_msg.header = msg.header
            self.image_pub.publish(output_msg)

            if detections:
                rospy.loginfo_throttle(
                    2.0,
                    "YOLO detections: %s",
                    ", ".join(
                        "{} ({:.2f})".format(
                            d["class"], d["confidence"]
                        )
                        for d in detections
                    )
                )
            else:
                rospy.loginfo_throttle(
                    5.0, "YOLO running: no objects detected yet"
                )

        except Exception as error:
            rospy.logerr_throttle(
                2.0, "YOLO image processing error: %s", error
            )


if __name__ == "__main__":
    try:
        YOLOCameraNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
