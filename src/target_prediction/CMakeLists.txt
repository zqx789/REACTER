cmake_minimum_required(VERSION 2.8.3)
project(target_prediction)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(catkin REQUIRED COMPONENTS 
    roscpp 
    std_msgs
    geometry_msgs
    nav_msgs
    message_generation 
    visualization_msgs
    uav_utils
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)

add_message_files(
  FILES
  Prediction.msg
  PredictionArray.msg
  )
  
generate_messages(
    DEPENDENCIES
    std_msgs
    geometry_msgs
    )
    
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES poly_predict
  CATKIN_DEPENDS message_runtime  
)

include_directories(
    include 
    SYSTEM 
    third_party
    ${catkin_INCLUDE_DIRS} 
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
)

add_library(poly_predict src/poly_prediction.cpp)
target_link_libraries(poly_predict
                      ${catkin_LIBRARIES} 
                      ${PCL_LIBRARIES})
