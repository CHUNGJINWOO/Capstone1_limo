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

# [R9x2 후보] ACL 수정 RMW(rmw_fastrtps 6.2.11 + PR #697)를 승인 묶음으로 등록한다. 세 값이 모두 있을 때만 켠다(기본: 배포판만 승인).
#   -DCLOCK_INGEST_ACL_RMW_PREFIX=<설치 prefix의 realpath> -DCLOCK_INGEST_ACL_RMW_CPP_BUILD_ID=<hex> -DCLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID=<hex>
set(CLOCK_INGEST_ACL_RMW_PREFIX "" CACHE STRING "ACL 수정 RMW 설치 prefix(realpath)")
set(CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID "" CACHE STRING "librmw_fastrtps_cpp.so의 ELF Build ID")
set(CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID "" CACHE STRING "librmw_fastrtps_shared_cpp.so의 ELF Build ID")
if(CLOCK_INGEST_ACL_RMW_PREFIX AND CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID AND CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID)
  target_compile_definitions(clock_ingest_frame PUBLIC
    CLOCK_INGEST_ACL_RMW_PREFIX="${CLOCK_INGEST_ACL_RMW_PREFIX}"
    CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID="${CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID}"
    CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID="${CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID}")
elseif(CLOCK_INGEST_ACL_RMW_PREFIX OR CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID OR CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID)
  message(FATAL_ERROR "ACL RMW 승인 묶음은 prefix와 두 Build ID를 모두 줘야 한다")
endif()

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
