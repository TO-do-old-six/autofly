cmake_minimum_required(VERSION 3.10)
project(pos_bridge)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  mavros
  quadrotor_msgs
  tf2
  tf2_geometry_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(bridge src/bridge.cpp)
target_link_libraries(bridge ${catkin_LIBRARIES})

