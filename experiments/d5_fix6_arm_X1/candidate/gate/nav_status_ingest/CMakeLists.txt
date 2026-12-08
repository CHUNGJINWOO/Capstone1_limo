cmake_minimum_required(VERSION 3.8)
project(nav_status_ingest LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(action_msgs REQUIRED)

add_executable(nav_status_ingest_node src/nav_status_ingest_node.cpp)
target_compile_features(nav_status_ingest_node PRIVATE cxx_std_17)
target_compile_options(nav_status_ingest_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(nav_status_ingest_node rclcpp rmw action_msgs)
install(TARGETS nav_status_ingest_node DESTINATION lib/${PROJECT_NAME})

ament_package()
