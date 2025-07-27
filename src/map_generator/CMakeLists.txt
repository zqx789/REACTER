cmake_minimum_required(VERSION 2.8.3)
project(map_generator)                        

set(CMAKE_BUILD_TYPE "Release")               
set(CMAKE_CXX_FLAGS "-std=c++14")             
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")   

find_package(catkin REQUIRED COMPONENTS       
  roscpp                                      
  rospy                                       
  std_msgs                                  
  geometry_msgs
  sensor_msgs
  nav_msgs
  pcl_ros
  pcl_conversions)
find_package(PCL REQUIRED)                                                                                                                    
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(                              
)

include_directories(                          
  ${catkin_INCLUDE_DIRS}                      
  ${EIGEN3_INCLUDE_DIR}                        
  ${PCL_INCLUDE_DIRS}                        
)

add_executable (manual_map_generating src/manual_map_generating.cpp)
target_link_libraries(manual_map_generating            
  ${catkin_LIBRARIES}                          
  ${PCL_LIBRARIES}
  yaml-cpp
  )                            

add_executable(publish_uav_pointcloud src/publish_uav_pointcloud.cpp)
target_link_libraries(publish_uav_pointcloud ${catkin_LIBRARIES})

add_executable(map_merger src/merge_map_node.cpp)
target_link_libraries(map_merger ${catkin_LIBRARIES})