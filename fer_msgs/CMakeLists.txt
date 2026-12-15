cmake_minimum_required(VERSION 3.16)
project(fer_msgs)
option(BUILD_TESTING "Build tests" OFF)
# Accept the workspace-wide option; hardware targets are defined in fer_driver.
option(FER_BUILD_HARDWARE "Build the libfranka hardware executables" ON)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(fer_model REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/StateData.msg" "msg/ControlData.msg" "msg/GripperState.msg"
  "msg/DynamicControlData.msg" "msg/TPIKPriorityLevel.msg" "msg/TPIKAction.msg"
  "msg/TaskStatus.msg" "srv/ControlCommand.srv" "srv/DriverCommand.srv"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs)
# Install the handwritten headers alongside the generated headers. Foxy's
# rosidl targets export include/ and Jazzy's export include/fer_msgs/.
set(msg_include_dir include/${PROJECT_NAME})
if("$ENV{ROS_DISTRO}" STREQUAL "foxy")
  set(msg_include_dir include)
endif()
install(DIRECTORY include/ DESTINATION ${msg_include_dir})
ament_export_include_directories(${msg_include_dir})
ament_export_dependencies(rosidl_default_runtime fer_model)
ament_package()
