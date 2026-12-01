# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Amer Ghazal

cmake_minimum_required(VERSION 3.22)
project(overlume_ros LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# The library is clang/libc++, this node is gcc/libstdc++: they meet only through the POD public
# headers and the shared library. Installed package, or overlume_DIR pointing at a staged prefix.
find_package(overlume 1.1 CONFIG REQUIRED)

add_executable(overlume_node src/overlume_node.cpp)
target_compile_definitions(overlume_node PRIVATE OVERLUME_THEMES_DIR="${overlume_THEMES_DIR}")
target_link_libraries(overlume_node overlume::overlume)
ament_target_dependencies(overlume_node rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros)

install(TARGETS overlume_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(smoke_test test/smoke_test.py TIMEOUT 120
    ENV OVERLUME_NODE_EXE=${CMAKE_CURRENT_BINARY_DIR}/overlume_node)
endif()

ament_package()
