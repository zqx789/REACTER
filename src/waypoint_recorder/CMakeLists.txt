cmake_minimum_required(VERSION 3.0.2)
project(waypoint_recorder)

# Set C++ standard
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find catkin and required ROS packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  std_msgs
)

# Find external dependencies
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# Declare catkin package
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp geometry_msgs nav_msgs visualization_msgs std_msgs
)

# Include directories
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# Add executable: waypoint_recorder node
add_executable(${PROJECT_NAME}_node
  src/waypoint_recorder.cpp
)
target_link_libraries(${PROJECT_NAME}_node
  ${catkin_LIBRARIES}
)

# Add executable: goal_publisher node
add_executable(goal_publisher_node
  src/goal_publisher.cpp
)
target_link_libraries(goal_publisher_node
  ${catkin_LIBRARIES}
  yaml-cpp
)
