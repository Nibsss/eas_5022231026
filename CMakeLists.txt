cmake_minimum_required(VERSION 3.0.2)
project(eas_5022231026)

find_package(catkin REQUIRED COMPONENTS
  rospy std_msgs std_srvs geometry_msgs sensor_msgs nav_msgs
  visualization_msgs actionlib actionlib_msgs move_base_msgs tf
  message_generation
)

add_message_files(FILES
  ObstacleStatus.msg
  MissionStatus.msg
)

add_service_files(FILES
  StartPatrol.srv
)

generate_messages(DEPENDENCIES std_msgs geometry_msgs)

catkin_package(CATKIN_DEPENDS rospy std_msgs geometry_msgs message_runtime)

catkin_install_python(PROGRAMS
  scripts/mission_manager.py
  scripts/safety_monitor.py
  scripts/patrol_logger.py
  scripts/pose_analysis.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config maps rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
