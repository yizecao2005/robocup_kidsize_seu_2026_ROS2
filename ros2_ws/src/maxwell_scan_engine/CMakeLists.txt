cmake_minimum_required(VERSION 3.8)
project(maxwell_scan_engine)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(maxwell_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(scan_engine_node src/scan_engine_node.cpp)

target_include_directories(scan_engine_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(scan_engine_node
  rclcpp
  maxwell_msgs
  sensor_msgs
)

install(TARGETS
  scan_engine_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
