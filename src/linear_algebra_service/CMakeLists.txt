cmake_minimum_required(VERSION 3.8)
project(linear_algebra_service)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Find ament and rosidl for interface generation
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

# Generate the service interface
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveLeastSquares.srv"
  DEPENDENCIES geometry_msgs
)

# Export runtime dependency so other packages can use the service
ament_export_dependencies(rosidl_default_runtime)

ament_package()

