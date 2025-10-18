cmake_minimum_required(VERSION 3.8)
project(rm_serial)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

ament_auto_find_build_dependencies()

# 库
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/serial_driver.cpp
  src/rm_serial.cpp
  src/gimbal_manager.cpp
  src/crc.cpp
)

# 补充目标依赖（即便用了 ament_cmake_auto，这里明确声明更稳）
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# 组件注册
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "rm_serial_driver::EXTSerialDriver"
  EXECUTABLE ${PROJECT_NAME}_node
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "rm_serial_driver::GimbalManagerNode"
  EXECUTABLE gimbal_manager_node
)

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)

