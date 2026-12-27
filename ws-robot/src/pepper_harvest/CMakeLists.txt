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

# 仅安装可执行 ROS 节点与独立工具脚本；
# fan_arc_planner.py 与 z1_controller_adapter.py 是被 import 的内部库模块，
# 绝不能放入 catkin_install_python，否则 Catkin 会在 devel/lib/pepper_harvest/
# 生成同名中继桩文件（relay stub），导致 roslaunch/rosrun 触发 ImportError！
catkin_install_python(PROGRAMS
  scripts/red_detector_node.py
  scripts/z1_velocity_monitor.py
  scripts/scissor_driver_node.py
  scripts/harvest_fsm_node.py
  scripts/check_fan_arc_ik.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
