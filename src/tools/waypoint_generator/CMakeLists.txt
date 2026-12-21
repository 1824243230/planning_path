cmake_minimum_required(VERSION 3.10)
project(waypoint_generator)

find_package(catkin REQUIRED COMPONENTS common_srvs geometry_msgs nav_msgs roscpp std_msgs tf)
catkin_package()

add_executable(waypoint_generator src/waypoint_generator.cpp)
target_compile_features(waypoint_generator PRIVATE cxx_std_17)
target_compile_options(waypoint_generator PRIVATE -Wall -O3 -march=native)
target_include_directories(waypoint_generator PRIVATE include ${catkin_INCLUDE_DIRS})
target_link_libraries(waypoint_generator ${catkin_LIBRARIES})
add_dependencies(waypoint_generator ${catkin_EXPORTED_TARGETS})
