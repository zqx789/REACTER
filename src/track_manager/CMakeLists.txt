cmake_minimum_required(VERSION 3.0.2)
project(track_manager)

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
  nav_msgs
  quadrotor_msgs
  visualization_msgs
  path_planning
  traj_optimize
  uav_utils
  pcl_ros
  pcl_conversions
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES 
 CATKIN_DEPENDS path_planning traj_optimize
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_executable(track_manager_node src/track_manager_node.cpp  src/track_manager.cpp)
target_link_libraries(track_manager_node 
                      ${catkin_LIBRARIES} 
                      ${PCL_LIBRARIES}
                      path_planning
                      traj_optimize)

add_executable(modifyPCL src/modifyPCL.cpp)
target_link_libraries(modifyPCL 
                      ${catkin_LIBRARIES} 
                      ${PCL_LIBRARIES})