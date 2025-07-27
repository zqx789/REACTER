cmake_minimum_required(VERSION 2.8.3)
project(uav_utils)

set(CMAKE_CXX_FLAGS "-std=c++14")
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -fPIC")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  quadrotor_msgs
  decomp_ros_utils
  plan_env
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS plan_env
  LIBRARIES uav_utils
)

include_directories(
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
    ${PCL_INCLUDE_DIRS}
    include
    )

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS 
      roscpp 
      std_msgs 
      nav_msgs 
      geometry_msgs 
      sensor_msgs 
      visualization_msgs 
      quadrotor_msgs 
      decomp_ros_utils
)

# add_library(uav_utils 
#    src/pose_utils.cpp)
add_executable(pub_los src/pub_los.cpp)
target_link_libraries(pub_los
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# 将节点编译为可执行文件
add_executable(data_saver_node src/data_saver.cpp)
target_link_libraries(data_saver_node
  ${catkin_LIBRARIES}
)