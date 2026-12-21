cmake_minimum_required(VERSION 3.10)
project(egvg_record)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs message_filters nav_msgs pcl_conversions pcl_ros roscpp sensor_msgs std_msgs tf
)
catkin_package()

add_executable(egvg_record src/egvg_record.cpp)
target_include_directories(egvg_record PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(egvg_record ${catkin_LIBRARIES})
install(TARGETS egvg_record RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
