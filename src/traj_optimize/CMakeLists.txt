cmake_minimum_required(VERSION 3.0.2)
project(traj_optimize)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  visualization_msgs
  uav_utils
  path_planning
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES traj_optimize
 CATKIN_DEPENDS path_planning
 )

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_library(traj_optimize  src/traj_optimize.cpp)
target_link_libraries(traj_optimize 
                      ${catkin_LIBRARIES} 
                      ${PCL_LIBRARIES}
                      path_planning)
