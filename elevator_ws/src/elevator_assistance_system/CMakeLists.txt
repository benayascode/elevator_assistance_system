cmake_minimum_required(VERSION 3.5)
project(elevator_assistance_system)

find_package(ament_cmake REQUIRED)
find_package(ament_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

ament_package()


