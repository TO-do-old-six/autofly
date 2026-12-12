cmake_minimum_required(VERSION 3.0.2)
project(box_detector)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  cv_bridge
  image_transport
  sensor_msgs
)
find_package(OpenCV REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

# 编译图像显示节点
add_executable(display_image_node src/display_image_node.cpp)
target_link_libraries(display_image_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})

add_executable(depth_reader_node src/depth_reader_node.cpp)
target_link_libraries(depth_reader_node
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)

add_executable(box3d_publisher src/box3d_publisher.cpp)
target_link_libraries(box3d_publisher
  ${catkin_LIBRARIES}
  ${OpenCV_LIBRARIES}
)


