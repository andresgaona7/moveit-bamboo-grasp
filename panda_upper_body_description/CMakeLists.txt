cmake_minimum_required(VERSION 3.16)
project(panda_upper_body_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})

ament_package()
