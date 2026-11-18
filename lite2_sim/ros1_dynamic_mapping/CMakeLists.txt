cmake_minimum_required(VERSION 3.0.2)
project(lite2_dynamic_mapping)

find_package(catkin REQUIRED COMPONENTS rospy tf tf2_ros nav_msgs sensor_msgs)
catkin_package()

catkin_install_python(PROGRAMS
  ${CMAKE_CURRENT_SOURCE_DIR}/../hardware/dynamic_map_layer_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(FILES
  ${CMAKE_CURRENT_SOURCE_DIR}/../hardware/dynamic_obstacle_layer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
