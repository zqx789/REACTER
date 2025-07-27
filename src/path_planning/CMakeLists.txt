cmake_minimum_required(VERSION 3.0.2)
project(path_planning)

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
  quadrotor_msgs
  odi_construct
  target_prediction
  plan_env
  uav_utils
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES path_planning
 CATKIN_DEPENDS target_prediction plan_env odi_construct
)

include_directories(
  include
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_library(path_planning  src/path_planning.cpp)
target_link_libraries(path_planning 
                      ${catkin_LIBRARIES} 
                      ${PCL_LIBRARIES}
                      poly_predict
                      odi_construct
                      plan_env)