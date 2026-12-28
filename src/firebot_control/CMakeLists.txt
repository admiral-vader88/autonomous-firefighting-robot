cmake_minimum_required(VERSION 3.0.2)
project(firebot_control)

find_package(catkin REQUIRED COMPONENTS
  message_generation
  roscpp
  std_msgs
)
find_package(gazebo REQUIRED)

add_message_files(FILES FireDetection.msg)
add_service_files(FILES Throw.srv)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  LIBRARIES catapult_plugin fire_plugin fire_extinguish
  CATKIN_DEPENDS message_runtime roscpp std_msgs
)

include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${GAZEBO_CXX_FLAGS}")

foreach(plugin catapult_plugin fire_plugin fire_extinguish)
  add_library(${plugin} SHARED src/${plugin}.cpp)
  add_dependencies(${plugin} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${plugin} ${GAZEBO_LIBRARIES} ${catkin_LIBRARIES})
endforeach()

install(TARGETS catapult_plugin fire_plugin fire_extinguish
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
