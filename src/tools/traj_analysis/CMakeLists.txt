cmake_minimum_required(VERSION 3.10)
project(traj_analysis)

find_package(catkin REQUIRED)
find_package(PythonLibs 3.8 REQUIRED)
find_package(Eigen3 REQUIRED)
find_path(TRAJ_EIGEN_INCLUDE_DIR Eigen/Dense HINTS ${EIGEN3_INCLUDE_DIR} PATH_SUFFIXES eigen3)
find_package(OpenCV REQUIRED)
catkin_package()

# Keep the three existing programs in catkin's libexec directory.
foreach(tool calPathInfo calTrajInfo drawTrajMap)
  add_executable(${tool} src/${tool}.cpp)
  target_include_directories(${tool} PRIVATE include ${TRAJ_EIGEN_INCLUDE_DIR}
      ${PYTHON_INCLUDE_DIRS} ${NUMPY_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(${tool} ${PYTHON_LIBRARIES})
endforeach()
target_link_libraries(drawTrajMap ${OpenCV_LIBS})
install(TARGETS calPathInfo calTrajInfo drawTrajMap RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/dynamic_scene.py scripts/record_trial.py scripts/score_trial.py scripts/impact_diagnosis.py
  scripts/summarize_trials.py scripts/run_trials.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config world DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

if(CATKIN_ENABLE_TESTING)
  foreach(case legacy isolation score summary matrix fixtures impact_diagnosis)
    catkin_add_nosetests(test/test_${case}.py
      WORKING_DIRECTORY ${CATKIN_DEVEL_PREFIX}/${CATKIN_PACKAGE_BIN_DESTINATION}
      DEPENDENCIES calPathInfo calTrajInfo)
  endforeach()
  option(TGH_GAZEBO_TESTS "Run isolated full Gazebo trials" OFF)
  if(TGH_GAZEBO_TESTS)
    find_package(rostest REQUIRED)
    add_rostest(test/closed_loop.test)
    add_rostest(test/default_navigation.test)
  endif()
endif()
