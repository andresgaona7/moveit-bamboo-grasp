cmake_minimum_required(VERSION 3.16)
project(grasp_core VERSION 0.1.0 LANGUAGES CXX)

# Plain CMake, no ROS: builds and tests on any machine. colcon also builds it
# (package.xml, build_type cmake) so the ROS 2 package can link against it.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(GRASP_CORE_BUILD_TESTS "Build the unit tests" ON)
option(GRASP_CORE_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

add_library(grasp_core
  src/trajectory_player.cpp
  src/arrival_monitor.cpp
  src/fake_arm.cpp
  src/reachability_grid.cpp
)
add_library(grasp_core::grasp_core ALIAS grasp_core)
target_include_directories(grasp_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(grasp_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
if(GRASP_CORE_WARNINGS_AS_ERRORS)
  target_compile_options(grasp_core PRIVATE -Werror)
endif()

add_executable(fake_arm_demo examples/fake_arm_demo.cpp)
target_link_libraries(fake_arm_demo PRIVATE grasp_core)

if(GRASP_CORE_BUILD_TESTS)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  enable_testing()
  add_executable(grasp_core_tests
    tests/test_trajectory_player.cpp
    tests/test_arrival.cpp
    tests/test_reachability_grid.cpp
  )
  target_link_libraries(grasp_core_tests PRIVATE grasp_core GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(grasp_core_tests)
endif()

# Install so other packages can find_package(grasp_core).
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
install(TARGETS grasp_core EXPORT grasp_coreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(TARGETS fake_arm_demo RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(EXPORT grasp_coreTargets NAMESPACE grasp_core:: DESTINATION share/${PROJECT_NAME}/cmake)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/grasp_coreConfig.cmake
  "include(\"\${CMAKE_CURRENT_LIST_DIR}/grasp_coreTargets.cmake\")\n")
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/grasp_coreConfigVersion.cmake
  COMPATIBILITY SameMajorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/grasp_coreConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/grasp_coreConfigVersion.cmake
  DESTINATION share/${PROJECT_NAME}/cmake)
install(FILES package.xml DESTINATION share/${PROJECT_NAME})
