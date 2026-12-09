cmake_minimum_required(VERSION 3.8)
project(anyplug_core)

find_package(ament_cmake REQUIRED)
install(PROGRAMS scripts/workcell_status DESTINATION lib/${PROJECT_NAME})

ament_package()
