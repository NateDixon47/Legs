cmake_minimum_required(VERSION 3.8)
project(robstride_can_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(can_msgs REQUIRED)
# The SDK's colcon package is named robstride_sdk, but its CMake package and
# exported target are both named robstride.
find_package(robstride REQUIRED)

add_executable(can_bridge_node src/can_bridge_node.cpp)
target_compile_features(can_bridge_node PUBLIC cxx_std_17)
ament_target_dependencies(can_bridge_node rclcpp can_msgs)
target_link_libraries(can_bridge_node robstride::robstride)

install(TARGETS can_bridge_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
