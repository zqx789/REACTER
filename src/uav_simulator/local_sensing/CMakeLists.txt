CMAKE_MINIMUM_REQUIRED(VERSION 2.8.3)
PROJECT(local_sensing)

SET(CMAKE_BUILD_TYPE Release)
SET(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++14")

find_package(CUDA REQUIRED)

SET(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS};-O3 -use_fast_math)
set(CUDA_NVCC_FLAGS 
      -gencode arch=compute_86,code=sm_86;
) 
SET(CUDA_PROPAGATE_HOST_FLAGS OFF)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS system filesystem)

find_package(catkin REQUIRED COMPONENTS
    roscpp roslib cmake_modules cv_bridge image_transport pcl_ros sensor_msgs geometry_msgs nodelet nav_msgs dynamic_reconfigure)
generate_dynamic_reconfigure_options(
  cfg/local_sensing.cfg
)

catkin_package(
    DEPENDS OpenCV Eigen Boost
    CATKIN_DEPENDS roscpp roslib image_transport pcl_ros
#INCLUDE_DIRS include
    LIBRARIES depth_render_cuda
)

include_directories(
  SYSTEM 
  #include 
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Eigen_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

CUDA_ADD_LIBRARY( depth_render_cuda
    src/depth_render.cu
)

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