cmake_minimum_required(VERSION 3.0.2)
project(corridor_debris_detector)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/debris_detector_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
