# CPU-only build of local_sensing (OSRR replication): same targets as the
# upstream CMakeLists.txt, but depth_render is plain C++ instead of CUDA.
CMAKE_MINIMUM_REQUIRED(VERSION 3.0.2)
PROJECT(local_sensing)

SET(CMAKE_BUILD_TYPE Release)
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14 -O3")

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)

find_package(catkin REQUIRED COMPONENTS
    roscpp roslib cmake_modules cv_bridge image_transport pcl_ros sensor_msgs geometry_msgs nodelet nav_msgs dynamic_reconfigure quadrotor_msgs)
generate_dynamic_reconfigure_options(
  cfg/local_sensing.cfg
)

catkin_package(
    CATKIN_DEPENDS roscpp roslib image_transport pcl_ros
    LIBRARIES depth_render_cuda
)

include_directories(
  SYSTEM
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

add_library(depth_render_cuda src/depth_render.cpp)

add_library(${PROJECT_NAME}_nodelet
  src/${PROJECT_NAME}_nodelet.cpp
)
target_link_libraries(${PROJECT_NAME}_nodelet
  depth_render_cuda
  ${OpenCV_LIBS}
  ${Boost_LIBRARIES}
  ${catkin_LIBRARIES}
)
add_dependencies(${PROJECT_NAME}_nodelet
${catkin_EXPORTED_TARGETS}
)
