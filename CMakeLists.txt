cmake_minimum_required(VERSION 3.14)
project(follow_the_gap_node CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_CXX_FLAGS         "-Wall -Wextra")
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_CXX_FLAGS_DEBUG   "-g")

# ── ROS2 dependencies ───────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)

# ── FTG node ────────────────────────────────────────────────────────────────
add_executable(ftg_node
  src/ftg_node.cpp
  FTG/FTG.cpp
)

target_include_directories(ftg_node PRIVATE
  FTG
)

ament_target_dependencies(ftg_node
  rclcpp
  sensor_msgs
  ackermann_msgs
)

# ── Install ──────────────────────────────────────────────────────────────────
install(TARGETS ftg_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch param config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
