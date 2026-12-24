cmake_minimum_required(VERSION 3.0.2)
project(firebot_control)

## Find necessary packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
)

find_package(gazebo REQUIRED)

## Declare catkin package
catkin_package(
  LIBRARIES fire_plugin fire_extinguish
  CATKIN_DEPENDS roscpp std_msgs
  DEPENDS gazebo
)

## Include directories
include_directories(
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
)

## Add the plugin library
add_library(fire_plugin SHARED src/fire_plugin.cpp)
target_link_libraries(fire_plugin ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})

add_library(fire_extinguish SHARED src/fire_extinguish.cpp)
target_link_libraries(fire_extinguish ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})

install(TARGETS fire_plugin fire_extinguish
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
