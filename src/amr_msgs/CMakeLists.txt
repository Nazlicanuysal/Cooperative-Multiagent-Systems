cmake_minimum_required(VERSION 3.8)
project(amr_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AgentCard.msg"
  "msg/TaskAnnouncement.msg"
  "msg/TaskStatus.msg"
  "msg/CbaaBid.msg"
  "msg/FleetEStop.msg"
  "msg/DeadlockEvent.msg"
  "msg/MotorRuntime.msg"
  "srv/SubmitTask.srv"
  "srv/ReportTaskResult.srv"
  "srv/DeadlockOverride.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Arayüz paketinde kaynak kodu yok: telif ve cpplint denetimleri atlanır.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
