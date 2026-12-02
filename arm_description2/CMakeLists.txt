cmake_minimum_required(VERSION 3.8)
project(arm_description2)

find_package(ament_cmake REQUIRED)
find_package(interfaces REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)



add_executable(pick_place_server src/pickandplace.cpp)
ament_target_dependencies(pick_place_server
  rclcpp rclcpp_action moveit_ros_planning_interface geometry_msgs interfaces control_msgs trajectory_msgs)

install(TARGETS pick_place_server DESTINATION lib/${PROJECT_NAME})

set(install_directories launch urdf meshes params rviz)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/marker")
  list(APPEND install_directories marker)
endif()

install(
  DIRECTORY ${install_directories}
  DESTINATION share/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/handdetect.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/handdetect_clde.py   
  DESTINATION lib/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/handpos.py   
  DESTINATION lib/${PROJECT_NAME}
)
install(
  PROGRAMS
    scripts/h.py   
  DESTINATION lib/${PROJECT_NAME}
  RENAME h
)


ament_package()
