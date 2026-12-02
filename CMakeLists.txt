cmake_minimum_required(VERSION 3.0.2)
project(hw3_apriltag)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  sensor_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/tag_pid_controller.py
  scripts/save_tag_frame.py
  yolo/yolo_camera_node.py
  yolo/compare_centroids.py
  yolo/save_yolo_frame.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
