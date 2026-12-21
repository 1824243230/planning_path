cmake_minimum_required(VERSION 2.8.3)
project(bspline_opt)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)
# find_package(glog REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  cv_bridge
#  nlopt
  plan_env
  bspline
)

find_package(NLopt REQUIRED)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES bspline_opt
 CATKIN_DEPENDS plan_env bspline
#  DEPENDS system_lib
)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
    ${NLOPT_INCLUDE_DIRS}
)

set(CMAKE_CXX_FLAGS "-std=c++17 ${CMAKE_CXX_FLAGS} -O3 -Wall")

add_library( bspline_opt 
    src/bspline_optimizer.cpp
    src/corridor_optimizer.cpp
    src/vehicle_check.cpp
    )
target_link_libraries( bspline_opt
    ${catkin_LIBRARIES} 
    ${NLOPT_LIBRARIES}
    # glog::glog
    )  

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_corridor_optimizer test/test_support.cpp
    test/test_constrained_solver.cpp test/test_vehicle.cpp test/test_retime.cpp)
  if(TARGET test_corridor_optimizer)
    target_link_libraries(test_corridor_optimizer bspline_opt ${catkin_LIBRARIES} gtest_main)
  endif()
  # Wrap the C solver entry only in this executable, including the C++ binding.
  catkin_add_gtest(test_nlopt_faults test/test_nlopt_faults.cpp
    src/corridor_optimizer.cpp src/vehicle_check.cpp)
  if(TARGET test_nlopt_faults)
    target_link_libraries(test_nlopt_faults ${NLOPT_LIBRARIES} gtest_main)
    set_property(TARGET test_nlopt_faults APPEND_STRING PROPERTY LINK_FLAGS " -Wl,--wrap=nlopt_optimize")
  endif()
  find_package(rostest REQUIRED)
  add_rostest_gtest(test_initial_parameters test/initial_parameters.test test/test_initial_parameters.cpp)
  if(TARGET test_initial_parameters)
    target_compile_options(test_initial_parameters PRIVATE -fno-access-control)
    target_link_libraries(test_initial_parameters bspline_opt ${catkin_LIBRARIES})
  endif()
endif()
