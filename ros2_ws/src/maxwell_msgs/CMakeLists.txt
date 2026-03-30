cmake_minimum_required(VERSION 3.8)
project(maxwell_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 基础依赖
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# 消息生成
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/WorldState.msg"
  "msg/BehaviorCmd.msg"
  "msg/WalkCmd.msg"
  "msg/ActionCmd.msg"
  "msg/ScanCmd.msg"
  "msg/JointCommand.msg"
  DEPENDENCIES std_msgs
)

# 导出运行依赖
ament_export_dependencies(rosidl_default_runtime)

ament_package()
