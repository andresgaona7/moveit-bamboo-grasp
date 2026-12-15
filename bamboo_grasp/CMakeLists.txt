cmake_minimum_required(VERSION 3.16)
project(bamboo_grasp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(grasp_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Shared MTC task builder.
add_library(bamboo_task src/bamboo_task.cpp)
target_include_directories(bamboo_task PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(bamboo_task
  rclcpp moveit_core moveit_task_constructor_core geometry_msgs moveit_msgs shape_msgs Eigen3)

add_executable(pick_place_node src/pick_place_node.cpp)
target_link_libraries(pick_place_node bamboo_task)
ament_target_dependencies(pick_place_node rclcpp moveit_ros_planning_interface)

add_executable(reachability_node src/reachability_node.cpp)
target_link_libraries(reachability_node bamboo_task grasp_core::grasp_core)
ament_target_dependencies(reachability_node rclcpp visualization_msgs)

add_executable(trajectory_executor_node src/trajectory_executor_node.cpp)
target_link_libraries(trajectory_executor_node grasp_core::grasp_core)
ament_target_dependencies(trajectory_executor_node rclcpp sensor_msgs std_msgs trajectory_msgs)

add_executable(fake_arm_node src/fake_arm_node.cpp)
target_link_libraries(fake_arm_node grasp_core::grasp_core)
ament_target_dependencies(fake_arm_node rclcpp sensor_msgs)

install(TARGETS bamboo_task
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS pick_place_node reachability_node trajectory_executor_node fake_arm_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/plot_reachability.py scripts/send_test_trajectory.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
