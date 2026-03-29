cmake_minimum_required(VERSION 3.8)
project(musubi)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(CURL REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

# ── topology_scanner 라이브러리 ──────────────────────────────
add_library(topology_scanner
  src/discovery/topology_scanner.cpp
)
ament_target_dependencies(topology_scanner
  rclcpp
  std_msgs
  rcl_interfaces
)

# ── nlp_node 라이브러리 ──────────────────────────────────────
add_library(nlp_node
  src/core/nlp_node.cpp
)
target_link_libraries(nlp_node
  CURL::libcurl
)
ament_target_dependencies(nlp_node
  rclcpp
  std_msgs
)

# ── musubi_scan 실행 파일 ────────────────────────────────────
add_executable(musubi_scan
  src/musubi_scan_node.cpp
)
target_link_libraries(musubi_scan
  topology_scanner
)
ament_target_dependencies(musubi_scan
  rclcpp
)

# ── musubi_nlp 실행 파일 ─────────────────────────────────────
add_executable(musubi_nlp
  src/musubi_nlp_node.cpp
)
target_link_libraries(musubi_nlp
  nlp_node
)
ament_target_dependencies(musubi_nlp
  rclcpp
)

# ── executor_node 라이브러리 ─────────────────────────────────
add_library(executor_node
  src/executor/executor_node.cpp
)
target_link_libraries(executor_node
  CURL::libcurl
)
ament_target_dependencies(executor_node
  rclcpp
  rclcpp_action
  std_msgs
  nav2_msgs
  geometry_msgs
)

# ── musubi_executor 실행 파일 ────────────────────────────────
add_executable(musubi_executor
  src/musubi_executor_node.cpp
)
target_link_libraries(musubi_executor
  executor_node
)
ament_target_dependencies(musubi_executor
  rclcpp
)

install(TARGETS
  topology_scanner
  nlp_node
  musubi_scan
  musubi_nlp
  executor_node
  musubi_executor  
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()