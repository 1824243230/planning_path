add_rostest_gtest(test_legacy test/legacy.test
  test/test_legacy.cpp src/kino_replan_fsm.cpp src/planner_manager.cpp)
if(TARGET test_legacy)
  add_dependencies(test_legacy ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(test_legacy ${catkin_LIBRARIES} ${PCL_LIBRARIES} Eigen3::Eigen)
  target_compile_options(test_legacy PRIVATE -O1 -g0)
  # Fixtures need access to legacy map buffers and timer callbacks. Restrict
  # that access to the test translation unit, keeping the original ABI.
  set_source_files_properties(test/test_legacy.cpp PROPERTIES COMPILE_FLAGS "-fno-access-control")
  # Test-only GNU ld observers for the two non-virtual methods. The real
  # implementations are called in both cases. Link errors flag ABI changes.
  set(LEGACY_SEARCH _ZN12fast_planner18KinodynamicAstar2D6searchEN5Eigen6MatrixIdLi3ELi1ELi0ELi3ELi1EEES3_S3_dS3_S3_dbbdb)
  set(LEGACY_RETIME _ZN12fast_planner17NonUniformBspline14reallocateTimeEb)
  target_compile_definitions(test_legacy PRIVATE LEGACY_SEARCH="${LEGACY_SEARCH}" LEGACY_RETIME="${LEGACY_RETIME}")
  set_property(TARGET test_legacy APPEND_STRING PROPERTY LINK_FLAGS
    " -Wl,--wrap=${LEGACY_SEARCH} -Wl,--wrap=${LEGACY_RETIME}")
endif()
