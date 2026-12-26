find_package(rostest REQUIRED)
add_rostest_gtest(test_research_map test/research_map.test test/test_research_map.cpp)
if(TARGET test_research_map)
  target_link_libraries(test_research_map plan_env ${catkin_LIBRARIES} ${PCL_LIBRARIES})
  target_compile_options(test_research_map PRIVATE -O1 -g0)
endif()

# Exercise the legacy dynamic distance query without constructing a ROS map.
catkin_add_gtest(test_legacy_predictions test/test_legacy_predictions.cpp)
if(TARGET test_legacy_predictions)
  target_link_libraries(test_legacy_predictions plan_env gtest_main)
  target_compile_options(test_legacy_predictions PRIVATE -fno-access-control -O1 -g0)
endif()
