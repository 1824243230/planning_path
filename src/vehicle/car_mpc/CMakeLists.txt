cmake_minimum_required(VERSION 3.0.2)
project(car_mpc)

add_compile_options(-std=c++17)
set(CMAKE_BUILD_TYPE "Release")

if(CMAKE_BUILD_TYPE STREQUAL "Debug")
  add_definitions(-DDEBUG_MODE)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O0 -Wall")
else()
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g -O3 -Wall")
endif()

find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  nodelet
  car_msgs
  bspline
  plan_manage
  pluginlib
  std_msgs
  tf
)

catkin_package(
  INCLUDE_DIRS include ${EIGEN3_INCLUDE_DIR}
  CATKIN_DEPENDS roscpp nodelet car_msgs std_msgs bspline plan_manage

)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_nodelet
  src/${PROJECT_NAME}_nodelet.cpp
)

target_link_libraries(${PROJECT_NAME}_nodelet
  Eigen3::Eigen
  ${catkin_LIBRARIES}
  osqp::osqp 
)

add_dependencies(${PROJECT_NAME}_nodelet
  ${catkin_EXPORTED_TARGETS}
)

catkin_install_python(PROGRAMS scripts/research_guard.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_install_python(PROGRAMS test/test_brake_sim.py test/test_controller_exit.py
    test/test_legacy_vehicle.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
  set(vehicle_test_nodes car_mpc_nodelet)
  if(TARGET car_simulator_nodelet)
    list(APPEND vehicle_test_nodes car_simulator_nodelet)
  endif()
  add_rostest(test/brake.test ARGS simulation:=true DEPENDENCIES ${vehicle_test_nodes})
  add_rostest(test/controller_exit.test DEPENDENCIES car_mpc_nodelet)
  add_rostest(test/legacy_vehicle.test DEPENDENCIES ${vehicle_test_nodes})
  catkin_add_gtest(test_reference test/test_reference.cpp)
  if(TARGET test_reference)
    target_link_libraries(test_reference Eigen3::Eigen ${catkin_LIBRARIES} osqp::osqp gtest_main)
    add_dependencies(test_reference ${catkin_EXPORTED_TARGETS})
  endif()
  add_rostest_gtest(test_control test/brake.test test/test_handover.cpp test/test_hold.cpp test/test_brake.cpp)
  if(TARGET test_control)
    target_link_libraries(test_control ${catkin_LIBRARIES})
    add_dependencies(test_control car_mpc_nodelet ${catkin_EXPORTED_TARGETS})
  endif()
endif()
