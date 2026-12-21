cmake_minimum_required(VERSION 2.8.3)
project(poly_traj)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED COMPONENTS common)

find_package(catkin REQUIRED COMPONENTS
roscpp
std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES poly_traj
)

include_directories(
# include
  ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIR}
)

add_library( poly_traj 
    src/polynomial_traj.cpp 
    )
target_link_libraries( poly_traj
    Eigen3::Eigen
    ${catkin_LIBRARIES} 
    )  

# Match Eigen allocation ABI in the other PCL-linked planner libraries.
target_compile_options(poly_traj PRIVATE ${PCL_COMPILE_OPTIONS})
