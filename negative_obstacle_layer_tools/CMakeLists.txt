cmake_minimum_required(VERSION 3.11)
project(negative_obstacle_layer_tools)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
