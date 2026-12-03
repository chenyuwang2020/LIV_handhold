cmake_minimum_required(VERSION 3.8)
project(joint_capture_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/X5Video.msg" "msg/X5ImuSample.msg" "msg/X5ImuBatch.msg" "msg/X5Exposure.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
