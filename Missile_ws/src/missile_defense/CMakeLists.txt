cmake_minimum_required(VERSION 3.0.2)
project(missile_defense)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  gazebo_msgs
  gazebo_ros
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs gazebo_msgs gazebo_ros
)

install(PROGRAMS
  scripts/missile_manager.py
  scripts/defense_system.py
  scripts/launch_cli.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch)
install(DIRECTORY worlds/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/worlds)
install(DIRECTORY models/ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/models)
