cmake_minimum_required(VERSION 3.8)
project(rv2aj_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/demo_trajectory.py scripts/gripper_mimic_relay.py DESTINATION lib/${PROJECT_NAME})

ament_package()
