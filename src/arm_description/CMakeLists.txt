cmake_minimum_required(VERSION 3.8)
project(arm_description)

find_package(ament_cmake REQUIRED)

# This package only contains data files (URDF, RViz config) - just install them.
install(DIRECTORY urdf rviz meshes DESTINATION share/${PROJECT_NAME})

ament_package()
