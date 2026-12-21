cmake_minimum_required(VERSION 2.8.3)
project(plan_env)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  cv_bridge
  message_filters
  tf
  pcl_conversions
  dynavoro
)
# find_package(glog REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)
find_package(OpenCV REQUIRED)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")
catkin_package(
 INCLUDE_DIRS include
 LIBRARIES plan_env
 CATKIN_DEPENDS roscpp std_msgs dynavoro
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${PCL_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${OpenCV_INCLUDE_DIRS}
)

link_directories(${PCL_LIBRARY_DIRS})
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17 ${CMAKE_CXX_FLAGS} -O3 -Wall")

add_library( plan_env 
    src/sdf_map.cpp 
    src/dynamic_scene.cpp
    src/ray_layers.cpp
    src/reachable_set.cpp
    src/interval_occupancy.cpp
    src/obstacle_tracker.cpp
    src/obj_predictor.cpp 
    src/edt_environment.cpp 
    src/raycast.cpp
    )
target_link_libraries( plan_env
    ${catkin_LIBRARIES} 
    ${PCL_LIBRARIES}
    )  

add_executable(obj_generator
    src/obj_generator.cpp 
    )
target_link_libraries(obj_generator 
    ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  include(test/map.cmake)
  catkin_add_gtest(test_perception test/test_dynamic_scene.cpp test/test_tracker.cpp test/test_ray_layers.cpp)
  catkin_add_gtest(test_corridor test/test_bounds.cpp test/test_sweep.cpp)
  if(TARGET test_corridor)
    target_link_libraries(test_corridor plan_env gtest_main)
  endif()
  if(TARGET test_perception)
    target_link_libraries(test_perception plan_env gtest_main)
  endif()
endif()
