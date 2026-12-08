cmake_minimum_required(VERSION 3.8)
project(limo_dist_edge)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# 경고를 오류로: 안전 경로 코드는 경고를 남겨 두지 않는다.
add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wno-sign-conversion -Werror)
# -DEDGE_SANITIZE=ON 이면 코어와 시험을 ASan+UBSan으로 빌드한다(메모리 범위·정의되지 않은 동작 검출).
option(EDGE_SANITIZE "Build core + tests with ASan/UBSan" OFF)
if(EDGE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(limo_dist_msgs REQUIRED)

# ROS 비의존 코어 라이브러리: 단위 시험과 노드가 같은 코드를 쓴다.
add_library(edge_gate_core src/edge_gate_core.cpp)
target_include_directories(edge_gate_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)

add_executable(edge_command_gate src/edge_command_gate_node.cpp)
target_link_libraries(edge_command_gate edge_gate_core)
ament_target_dependencies(edge_command_gate rclcpp geometry_msgs std_msgs std_srvs limo_dist_msgs)

install(TARGETS edge_gate_core edge_command_gate
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_edge_gate_core test/test_edge_gate_core.cpp)
  target_link_libraries(test_edge_gate_core edge_gate_core)
  # 2026-11-26: codex-02 P0 회귀(만료 직후 명령 콜백 순서)와 안전 계약(승인·fault epoch·시간 경계·속성 시험)
  ament_add_gtest(test_edge_gate_regression test/test_edge_gate_regression.cpp)
  target_link_libraries(test_edge_gate_regression edge_gate_core)
  ament_add_gtest(test_edge_gate_contract test/test_edge_gate_contract.cpp)
  target_link_libraries(test_edge_gate_contract edge_gate_core)
  # [후보 2026-11-29] 정상 세션 종료(close_session)
  ament_add_gtest(test_edge_gate_close test/test_edge_gate_close.cpp)
  target_link_libraries(test_edge_gate_close edge_gate_core)
endif()
ament_package()
