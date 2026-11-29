cmake_minimum_required(VERSION 3.0.2)
project(cmu_lite2_bridge)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  nav_msgs
  sensor_msgs
  tf
  pcl_ros
  pcl_conversions
)

find_package(PCL REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp std_msgs std_srvs nav_msgs sensor_msgs tf pcl_ros pcl_conversions
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

add_executable(cmu_lite2_bridge_node src/cmu_lite2_bridge_node.cpp)
set(LITE2_HEIGHT_INCLUDE_DIR
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../lite2_sim/hardware/navigation_height"
  CACHE PATH "Directory containing Lite2 height projection geometry")
target_include_directories(cmu_lite2_bridge_node PRIVATE "${LITE2_HEIGHT_INCLUDE_DIR}")
target_link_libraries(cmu_lite2_bridge_node
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
