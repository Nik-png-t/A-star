cmake_minimum_required(VERSION 3.0.2)
project(A*)
set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  sensor_msgs
  roscpp
  pcl_ros
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(algorithm_lib STATIC src/A_STAR_algorithm.cpp)

add_executable(a_star_node src/A_STAR_node.cpp)

target_link_libraries(a_star_node algorithm_lib ${catkin_LIBRARIES})
