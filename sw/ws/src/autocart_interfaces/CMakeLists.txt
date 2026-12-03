cmake_minimum_required(VERSION 3.8)
project(autocart_interfaces)

# GCC >= 13 no longer pulls <cstdint> in transitively; Humble's generated headers (e.g. unique_identifier_msgs,
# used by actions) rely on it. Harmless on Ubuntu 22.04's GCC 11.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_GREATER_EQUAL 13)
  add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-include$<SEMICOLON>cstdint>)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RobotStatus.msg"
  "msg/Fault.msg"
  "action/MoveJoints.action"
  "action/FollowJointPath.action"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
