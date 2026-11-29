cmake_minimum_required(VERSION 3.0.2)
project(lite2_sim)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS scripts/run_onboard_navigation.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(PROGRAMS scripts/run_rescue_vision.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(PROGRAMS scripts/run_finish_marker.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
