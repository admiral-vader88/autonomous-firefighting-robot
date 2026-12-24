cmake_minimum_required(VERSION 3.0.2)
project(firebot_description)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  urdf
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/collision_avoidance.py
  scripts/fire_navigation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch meshes models worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
