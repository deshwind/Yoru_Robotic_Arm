cmake_minimum_required(VERSION 3.8)
project(arm_gazebo)

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# gripper_sim: flex (force) sensors on the finger pads + grasp fix
# fragile:     objects that "break" when squeezed too hard
foreach(plugin gripper_sim fragile)
  add_library(arm_${plugin} SHARED src/${plugin}.cpp)
  target_include_directories(arm_${plugin} PUBLIC ${GAZEBO_INCLUDE_DIRS})
  target_link_libraries(arm_${plugin} ${GAZEBO_LIBRARIES})
  ament_target_dependencies(arm_${plugin} gazebo_ros rclcpp std_msgs)
  target_compile_features(arm_${plugin} PUBLIC cxx_std_17)
  install(TARGETS arm_${plugin} LIBRARY DESTINATION lib)
endforeach()

ament_package()
