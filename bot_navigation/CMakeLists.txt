cmake_minimum_required(VERSION 3.8)
project(bot_navigation)

find_package(ament_cmake REQUIRED)

# Config, launch files, RViz views and saved maps are installed to share/bot_navigation
install(DIRECTORY config launch rviz maps DESTINATION share/${PROJECT_NAME})

ament_package()
