cmake_minimum_required(VERSION 3.8)
project(bot_control)

find_package(ament_cmake REQUIRED)

# Install the controller config and launch file
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()