cmake_minimum_required(VERSION 3.16)
project(pcl_reg CXX)
set(CMAKE_CXX_STANDARD 14)
# 설치돼 있는 시스템 PCL 만 쓴다. 새 패키지를 받지 않는다.
find_package(PCL 1.12 REQUIRED COMPONENTS common features registration search)
add_executable(pcl_reg pcl_reg.cpp)
include_directories(${PCL_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})
target_link_libraries(pcl_reg ${PCL_LIBRARIES})
