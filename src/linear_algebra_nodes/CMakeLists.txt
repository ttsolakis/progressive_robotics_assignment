cmake_minimum_required(VERSION 3.8)
project(linear_algebra_nodes)

# Use modern C++
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(linear_algebra_service REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

# Client node
add_executable(linear_algebra_client
  src/linear_algebra_client.cpp
)

ament_target_dependencies(linear_algebra_client
  rclcpp
  geometry_msgs
  linear_algebra_service
  yaml-cpp
  ament_index_cpp
)

target_include_directories(linear_algebra_client PRIVATE
  include
)

target_link_libraries(linear_algebra_client
  yaml-cpp
)

# Server node
add_executable(linear_algebra_server
  src/linear_algebra_server.cpp
)

ament_target_dependencies(linear_algebra_server
  rclcpp
  geometry_msgs
  linear_algebra_service
)

target_include_directories(linear_algebra_server PRIVATE
  include
)

install(TARGETS
  linear_algebra_client
  linear_algebra_server
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
