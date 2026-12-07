cmake_minimum_required(VERSION 3.8)
project(agv_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArucoDetection.msg"
  "msg/ControlMode.msg"
  "msg/LineObservation.msg"
  "msg/MarkerObservation.msg"
  "msg/MissionState.msg"
  "msg/ModeRequest.msg"
  "msg/MotionCommand.msg"
  "msg/MotionStatus.msg"
  "msg/SpeedLimits.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
