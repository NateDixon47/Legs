cmake_minimum_required(VERSION 3.8)
project(state_estimation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# The filter itself: plain C++ with no ROS in it, so it can be linked into the node
# and into a test binary that replays logged IMU samples without starting ROS.
# Eigen lives under /usr/include/eigen3, which is not on the default include path.
add_library(attitude_filter src/attitude_filter.cpp)
target_include_directories(attitude_filter PUBLIC include)
target_link_libraries(attitude_filter Eigen3::Eigen)

add_executable(estimator_node src/estimator_node.cpp)
target_link_libraries(estimator_node attitude_filter)
ament_target_dependencies(estimator_node rclcpp sensor_msgs)

install(TARGETS estimator_node DESTINATION lib/${PROJECT_NAME})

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
