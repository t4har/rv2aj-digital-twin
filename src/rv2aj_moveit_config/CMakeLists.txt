cmake_minimum_required(VERSION 3.8)
project(rv2aj_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/move_to_point.py scripts/pick_place_demo.py DESTINATION lib/${PROJECT_NAME})

ament_package()
