cmake_minimum_required(VERSION 3.16)
project(so101_mcp_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/MoveTo.srv"
  "srv/Jog.srv"
  "srv/MoveJoints.srv"
  "srv/Gripper.srv"
  "srv/NamedPose.srv"
  "srv/PixelToTable.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
