cmake_minimum_required(VERSION 3.0.2)
project(gazebo_simulator)


set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17 ${CMAKE_CXX_FLAGS} -O3 -Wall")
find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  tf
  gazebo_ros
  velodyne_gazebo_plugins
)
catkin_package()

# The pose-driven simulator publishes its own odometry. Keep the RotorS
# world bridge in the original scene for the physics-driven launch.
set(scene_file "${CMAKE_CURRENT_SOURCE_DIR}/world/scene_6.world")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${scene_file}")
file(READ "${scene_file}" scene_xml)
string(REPLACE "<plugin name='ros_interface_plugin' filename='librotors_gazebo_ros_interface_plugin.so'/>"
               "" pose_scene_xml "${scene_xml}")
file(WRITE "${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_SHARE_DESTINATION}/world/scene_6_pose.world"
           "${pose_scene_xml}")

include_directories(${catkin_INCLUDE_DIRS})


add_library(tgh_velodyne_gpu SHARED src/velodyne_gpu.cpp)
target_compile_definitions(tgh_velodyne_gpu PRIVATE GAZEBO_GPU_RAY=1)
target_link_libraries(tgh_velodyne_gpu ${catkin_LIBRARIES} gazebo_sensors)
install(TARGETS tgh_velodyne_gpu LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})

add_executable(record_gazebo_data src/record_gazebo_data.cc)
target_link_libraries(record_gazebo_data ${catkin_LIBRARIES})
