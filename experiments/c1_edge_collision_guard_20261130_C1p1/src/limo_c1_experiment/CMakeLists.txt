cmake_minimum_required(VERSION 3.8)
project(limo_c1_experiment)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 시험 요청과 증거를 별도 타입으로 정의한다. 이 패키지에는 속도 출력 실행 파일이 없다.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/C1Request.msg"
  "msg/C1Evidence.msg"
)
ament_python_install_package(c1_guard)
install(PROGRAMS c1_node DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
