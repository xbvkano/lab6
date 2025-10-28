cmake_minimum_required(VERSION 3.5)
project(raceline_markers)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(interactive_markers REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# ---- Executable ----
add_executable(raceline_markers src/raceline_markers.cpp)
ament_target_dependencies(raceline_markers
  rclcpp
  visualization_msgs
  interactive_markers
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  std_srvs
)

# ---- Install ----
install(TARGETS raceline_markers
  DESTINATION lib/${PROJECT_NAME}
)

# ---- Testing (optional) ----
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # set(ament_cmake_copyright_FOUND TRUE)
  # set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
