cmake_minimum_required(VERSION 3.8)
project(limo_dist_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CmdEnvelope.msg"
  "msg/EdgeHeartbeat.msg"
  "srv/OpenSession.srv"
  "srv/ApproveDrive.srv"
  "srv/CloseSession.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
