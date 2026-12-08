cmake_minimum_required(VERSION 3.8)
project(clock_ingest LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(std_msgs REQUIRED)

# 프레임과 대기열은 ROS 그래프 없이 바이트 단위로 검증한다.
add_library(clock_ingest_frame STATIC src/frame.cpp src/runtime_identity.cpp)
target_include_directories(clock_ingest_frame PUBLIC include)
target_compile_features(clock_ingest_frame PUBLIC cxx_std_17)
target_compile_options(clock_ingest_frame PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(clock_ingest_frame PUBLIC ${CMAKE_DL_LIBS})

add_executable(clock_ingest_node src/clock_ingest_node.cpp)
target_link_libraries(clock_ingest_node clock_ingest_frame)
ament_target_dependencies(clock_ingest_node rclcpp rmw std_msgs)
target_compile_options(clock_ingest_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS clock_ingest_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frame test/test_frame.cpp)
  target_link_libraries(test_frame clock_ingest_frame)
  add_library(unverified_fixture SHARED test/unverified_library.cpp)
  set_target_properties(unverified_fixture PROPERTIES OUTPUT_NAME rmw_fastrtps_cpp
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/unverified")
  add_dependencies(test_frame unverified_fixture)
  target_compile_definitions(test_frame PRIVATE UNVERIFIED_FIXTURE="$<TARGET_FILE:unverified_fixture>")
endif()

ament_package()
