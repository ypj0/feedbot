cmake_minimum_required(VERSION 3.10)
project(feedbot_docking)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(charge_dock_node
  src/charge_dock_node.cpp
  src/dock_icp.cpp
)
target_include_directories(charge_dock_node PRIVATE include)
ament_target_dependencies(charge_dock_node
  rclcpp
  geometry_msgs
  sensor_msgs
  diagnostic_msgs
  nav_msgs
  std_srvs
)
target_link_libraries(charge_dock_node Eigen3::Eigen)
target_compile_options(charge_dock_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS charge_dock_node DESTINATION lib/${PROJECT_NAME})

ament_package()
