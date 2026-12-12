cmake_minimum_required(VERSION 3.0.2)
project(px4_control)

find_package(catkin REQUIRED COMPONENTS 
  roscpp 
  geometry_msgs 
  quadrotor_msgs   # <--- 加上这一行
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/c_library_v2/common
)


add_executable(pose_control src/pose_control.cpp)
target_link_libraries(pose_control ${catkin_LIBRARIES})

