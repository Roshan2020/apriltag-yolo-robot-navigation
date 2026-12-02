#!/usr/bin/env python3

import math
import rospy

from geometry_msgs.msg import Twist
from apriltag_ros.msg import AprilTagDetectionArray


class TagPIDController:

    def __init__(self):
        rospy.init_node("tag_pid_controller")

        self.tag_id = rospy.get_param("~tag_id", 1)
        self.mode = rospy.get_param("~mode", "angular")
        self.target_distance = rospy.get_param("~target_distance", 0.60)

        if self.mode not in ("angular", "distance", "combined"):
            raise ValueError("Mode must be angular, distance, or combined")

        # Angular PID gains
        self.kp_angular = rospy.get_param("~kp_angular", 0.8)
        self.ki_angular = rospy.get_param("~ki_angular", 0.0)
        self.kd_angular = rospy.get_param("~kd_angular", 0.05)

        # Distance PID gains
        self.kp_distance = rospy.get_param("~kp_distance", 0.35)
        self.ki_distance = rospy.get_param("~ki_distance", 0.0)
        self.kd_distance = rospy.get_param("~kd_distance", 0.02)

        # Conservative velocity limits
        self.max_angular = 0.25
        self.max_linear = 0.10

        self.previous_angular_error = None
        self.previous_distance_error = None
        self.previous_time = None

        self.angular_integral = 0.0
        self.distance_integral = 0.0

        self.last_detection_time = None
        self.command = Twist()

        self.cmd_pub = rospy.Publisher(
            "/cmd_vel", Twist, queue_size=10
        )

        self.sub = rospy.Subscriber(
            "/tag_detections",
            AprilTagDetectionArray,
            self.detection_callback
        )

        rospy.on_shutdown(self.stop_robot)

        rospy.loginfo(
            "PID started | mode=%s | target ID=%d | target distance=%.2f m",
            self.mode, self.tag_id, self.target_distance
        )

        self.run()

    @staticmethod
    def clamp(value, limit):
        return max(-limit, min(limit, value))

    def detection_callback(self, msg):

        detection = None

        for item in msg.detections:
            if self.tag_id in item.id:
                detection = item
                break

        if detection is None:
            self.command = Twist()
            self.last_detection_time = None
            return

        position = detection.pose.pose.pose.position

        x = position.x
        z = position.z

        if z <= 0.0:
            self.command = Twist()
            self.last_detection_time = None
            return

        now = rospy.Time.now()

        angular_error = math.atan2(x, z)
        distance_error = z - self.target_distance

        # Avoid derivative kick on the first detection
        if self.previous_time is None:
            dt = 0.0
            angular_derivative = 0.0
            distance_derivative = 0.0
        else:
            dt = (now - self.previous_time).to_sec()
            dt = max(0.001, min(dt, 0.5))

            angular_derivative = (
                angular_error - self.previous_angular_error
            ) / dt

            distance_derivative = (
                distance_error - self.previous_distance_error
            ) / dt

        if dt > 0.0:
            self.angular_integral += angular_error * dt
            self.distance_integral += distance_error * dt

        self.angular_integral = self.clamp(
            self.angular_integral, 1.0
        )
        self.distance_integral = self.clamp(
            self.distance_integral, 1.0
        )

        angular_output = (
            self.kp_angular * angular_error
            + self.ki_angular * self.angular_integral
            + self.kd_angular * angular_derivative
        )

        distance_output = (
            self.kp_distance * distance_error
            + self.ki_distance * self.distance_integral
            + self.kd_distance * distance_derivative
        )

        self.previous_angular_error = angular_error
        self.previous_distance_error = distance_error
        self.previous_time = now

        self.command = Twist()

        if self.mode in ("angular", "combined"):
            # Camera-right target requires negative angular velocity
            if abs(angular_error) > 0.015:
                self.command.angular.z = self.clamp(
                    -angular_output, self.max_angular
                )

        if self.mode in ("distance", "combined"):
            if abs(distance_error) > 0.04:
                self.command.linear.x = self.clamp(
                    distance_output, self.max_linear
                )

        self.last_detection_time = now

        rospy.loginfo_throttle(
            1.0,
            "ID=%d | x=%.3f | z=%.3f | angle=%.3f rad | "
            "distance_error=%.3f m | linear=%.3f | angular=%.3f",
            self.tag_id, x, z, angular_error,
            distance_error,
            self.command.linear.x,
            self.command.angular.z
        )

    def run(self):

        rate = rospy.Rate(10)

        while not rospy.is_shutdown():

            if self.last_detection_time is None:
                command = Twist()
            else:
                age = (
                    rospy.Time.now() - self.last_detection_time
                ).to_sec()

                if age > 0.4:
                    command = Twist()
                else:
                    command = self.command

            self.cmd_pub.publish(command)
            rate.sleep()

    def stop_robot(self):
        self.cmd_pub.publish(Twist())
        rospy.sleep(0.2)


if __name__ == "__main__":
    try:
        TagPIDController()
    except rospy.ROSInterruptException:
        pass
