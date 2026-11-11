cmake_minimum_required(VERSION 3.16)
project(delta_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TriggerEvent.msg" "msg/McuState.msg" "msg/MoveCommand.msg" "msg/IoCommand.msg"
  "msg/CapObservation.msg" "msg/CapObservationArray.msg" "msg/CapDecision.msg"
  "msg/PickEvent.msg" "msg/Fault.msg" "msg/CapTruth.msg" "msg/GroundTruth.msg"
  "srv/SetMode.srv" "srv/SetConveyor.srv"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
