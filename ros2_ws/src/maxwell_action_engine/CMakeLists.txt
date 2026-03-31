cmake_minimum_required(VERSION 3.8)
project(maxwell_action_engine)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(maxwell_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(maxwell_common REQUIRED)
find_package(ament_index_cpp REQUIRED)

# ========== action_engine_node ==========
add_executable(action_engine_node
  src/action_engine_node.cpp
  src/action_engine_main.cpp
)

target_include_directories(action_engine_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(action_engine_node
  rclcpp
  maxwell_msgs
  sensor_msgs
  std_msgs
  maxwell_common
  ament_index_cpp
)

# ========== bridge_node ==========
add_executable(bridge_node
  src/bridge_node.cpp
)

target_include_directories(bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(bridge_node
  rclcpp
  maxwell_msgs
)

# ========== install ==========
install(TARGETS action_engine_node bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
