cmake_minimum_required(VERSION 3.10)
project(sensor_conversion)

set(CMAKE_CXX_STANDARD 17)
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs message_filters nav_msgs pcl_ros roscpp sensor_msgs std_msgs tf tf2_ros
)
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES slam_output
  CATKIN_DEPENDS geometry_msgs message_filters nav_msgs pcl_ros roscpp sensor_msgs std_msgs tf tf2_ros
)
include_directories(include ${catkin_INCLUDE_DIRS})

add_library(slam_output src/slam_output.cpp)
target_link_libraries(slam_output ${catkin_LIBRARIES})
add_dependencies(slam_output ${catkin_EXPORTED_TARGETS})

add_executable(slam_sim_output_node src/slam_output_node.cpp)
add_dependencies(slam_sim_output_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(slam_sim_output_node slam_output ${catkin_LIBRARIES})
