cmake_minimum_required(VERSION 3.8)
project(rm_semi_auto)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# =========================
# 1) Dependencies
# =========================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# Protobuf (for custom-client protocol payload)
find_package(Protobuf REQUIRED)

# =========================
# 2) Protobuf generate (.pb.h/.pb.cc)
# =========================
# 你的 proto 文件路径（你需要在 rm_semi_auto/proto/guard_ctrl.proto 放好）
set(PROTO_FILE ${CMAKE_CURRENT_SOURCE_DIR}/proto/guard_ctrl.proto)

# 生成 guard_ctrl.pb.cc / guard_ctrl.pb.h 到 build 目录
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILE})

# 让编译器能找到生成的 pb.h，以及 protobuf include
include_directories(${CMAKE_CURRENT_BINARY_DIR})
include_directories(${Protobuf_INCLUDE_DIRS})

# =========================
# 3) Build executables
# =========================

# --- keyboard node ---
add_executable(semi_auto_keyboard src/semi_auto_keyboard.cpp)
ament_target_dependencies(semi_auto_keyboard rclcpp std_msgs)

# --- judge sender node (ROS2 + Protobuf + MQTT) ---
add_executable(judge_sender
  src/judge_sender.cpp
  ${PROTO_SRCS}
  ${PROTO_HDRS}
)
ament_target_dependencies(judge_sender rclcpp std_msgs)

# =========================
# 4) Link libraries (Protobuf + Paho MQTT)
# =========================
# 你机器上确认存在：
#   libpaho-mqttpp3.so
#   libpaho-mqtt3as.so / libpaho-mqtt3a.so
# 所以我们优先用 mqtt3as（异步 + SSL），如果找不到就退回 mqtt3a
find_library(PAHO_MQTTPP_LIB NAMES paho-mqttpp3)
find_library(PAHO_MQTT_C_LIB  NAMES paho-mqtt3as paho-mqtt3a)

if(NOT PAHO_MQTTPP_LIB)
  message(FATAL_ERROR "Cannot find Paho MQTT C++ library: paho-mqttpp3")
endif()
if(NOT PAHO_MQTT_C_LIB)
  message(FATAL_ERROR "Cannot find Paho MQTT C library: paho-mqtt3as or paho-mqtt3a")
endif()

target_link_libraries(judge_sender
  ${Protobuf_LIBRARIES}
  ${PAHO_MQTTPP_LIB}
  ${PAHO_MQTT_C_LIB}
)

# =========================
# 5) Install
# =========================
install(TARGETS
  semi_auto_keyboard
  judge_sender
  DESTINATION lib/${PROJECT_NAME}
)

# =========================
# 6) Testing (keep)
# =========================
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

