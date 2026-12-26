cmake_minimum_required(VERSION 2.8.3)
project(path_searching)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  plan_env
  cv_bridge
  nav_msgs
  
)


catkin_package(
 INCLUDE_DIRS include
 LIBRARIES path_searching
 CATKIN_DEPENDS plan_env 
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
)

set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_BUILD_TYPE "Release")

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_definitions(-DDEBUG_MODE)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O0 -Wall")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O3 -Wall")
endif()

add_library( path_searching 
    src/kinodynamic_astar.cpp 
    src/kinodynamic_astar_2D.cpp 
    src/timed_search.cpp
    src/astar.cpp
    src/astar_2D.cpp
    src/topo_prm.cpp
    src/dubins.cpp
    src/jump_point_search.cpp
    )
target_link_libraries( path_searching
    ${catkin_LIBRARIES} 
    )  

if(CATKIN_ENABLE_TESTING)
  # Link the original searches against a deterministic distance fixture, so
  # these tests run without a ROS master or a map server.
  catkin_add_gtest(test_grid_astar test/test_grid_astar.cpp src/astar.cpp src/astar_2D.cpp)
  if(TARGET test_grid_astar)
    target_link_libraries(test_grid_astar ${roscpp_LIBRARIES} gtest_main)
    target_compile_options(test_grid_astar PRIVATE -O1 -g0)
    set_source_files_properties(test/test_grid_astar.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
  endif()
  catkin_add_gtest(test_jps test/test_jps.cpp src/jump_point_search.cpp)
  if(TARGET test_jps)
    target_link_libraries(test_jps ${roscpp_LIBRARIES} gtest_main)
    target_compile_options(test_jps PRIVATE -O1 -g0)
    set_source_files_properties(test/test_jps.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
  endif()
  catkin_add_gtest(test_timed_search test/test_timed_search.cpp)
  if(TARGET test_timed_search)
    target_link_libraries(test_timed_search path_searching gtest_main)
  endif()
endif()
