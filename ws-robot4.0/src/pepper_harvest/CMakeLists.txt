cmake_minimum_required(VERSION 3.0.2)
project(pepper_harvest)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  cv_bridge
  tf2_ros
  message_generation
)

add_service_files(
  FILES
  TriggerCut.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs sensor_msgs geometry_msgs cv_bridge tf2_ros message_runtime
)

catkin_install_python(PROGRAMS
  scripts/red_detector_node.py
  scripts/fan_arc_planner.py
  scripts/z1_controller_adapter.py
  scripts/z1_velocity_monitor.py
  scripts/scissor_driver_node.py
  scripts/harvest_fsm_node.py
  scripts/check_fan_arc_ik.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
