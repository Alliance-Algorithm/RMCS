cmake_minimum_required(VERSION 3.12)

project(arm_7dof_description)

find_package(ament_cmake_auto REQUIRED)

install(DIRECTORY meshes urdf launch config DESTINATION share/${PROJECT_NAME})

ament_auto_package()
