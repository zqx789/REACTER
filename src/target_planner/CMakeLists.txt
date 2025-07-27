cmake_minimum_required(VERSION 2.8.3)

project(target_planner)

set(CMAKE_CXX_FLAGS "-std=c++14")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")

set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} ${PROJECT_SOURCE_DIR}/cmake)

find_package(Eigen3 REQUIRED)
find_package(ompl REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  quadrotor_msgs
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  gcopter
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    ${OMPL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    include
)

## 声明 catkin 包
catkin_package(
  INCLUDE_DIRS include
  # LIBRARIES target_planner
  CATKIN_DEPENDS quadrotor_msgs roscpp std_msgs geometry_msgs sensor_msgs visualization_msgs gcopter
)

add_executable(target_planner_node src/target_planner_node.cpp src/target_planner.cpp)
target_link_libraries(target_planner_node
  ${OMPL_LIBRARIES}
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
add_dependencies(target_planner_node ${catkin_EXPORTED_TARGETS})