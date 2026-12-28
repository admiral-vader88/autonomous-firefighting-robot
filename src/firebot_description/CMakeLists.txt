cmake_minimum_required(VERSION 3.0.2)
project(firebot_description)

find_package(catkin REQUIRED COMPONENTS
  rospy
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/collision_avoidance.py
  scripts/fire_detector.py
  scripts/fire_navigation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch meshes models weights worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
