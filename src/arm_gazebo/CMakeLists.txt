cmake_minimum_required(VERSION 3.8)
project(arm_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)

add_library(arm_grasp_fix SHARED src/grasp_fix.cpp)
target_include_directories(arm_grasp_fix PUBLIC ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(arm_grasp_fix ${GAZEBO_LIBRARIES})
target_compile_features(arm_grasp_fix PUBLIC cxx_std_17)

install(TARGETS arm_grasp_fix LIBRARY DESTINATION lib)

ament_package()
