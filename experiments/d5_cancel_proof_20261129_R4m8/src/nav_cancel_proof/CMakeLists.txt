cmake_minimum_required(VERSION 3.8)
project(nav_cancel_proof LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rmw REQUIRED)
find_package(rmw_fastrtps_cpp REQUIRED)
find_package(rmw_fastrtps_shared_cpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)
find_package(action_msgs REQUIRED)
find_package(fastrtps REQUIRED)
find_package(fastcdr REQUIRED)

# 판정은 ROS 그래프 없이 단위 시험한다.
add_library(nav_proof_core STATIC src/proof.cpp src/runtime_identity.cpp)
target_include_directories(nav_proof_core PUBLIC include)
target_compile_features(nav_proof_core PUBLIC cxx_std_17)
target_compile_options(nav_proof_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(nav_proof_core PUBLIC ${CMAKE_DL_LIBS})

add_executable(nav_proof_node src/nav_proof_node.cpp)
target_compile_options(nav_proof_node PRIVATE -Wall -Wextra)
ament_target_dependencies(nav_proof_node rclcpp rcl rmw rmw_fastrtps_cpp rmw_fastrtps_shared_cpp rosidl_typesupport_cpp action_msgs)
target_link_libraries(nav_proof_node nav_proof_core fastrtps fastcdr)
install(TARGETS nav_proof_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_proof test/test_proof.cpp)
  target_link_libraries(test_proof nav_proof_core)
endif()

ament_package()
