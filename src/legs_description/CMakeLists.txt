cmake_minimum_required(VERSION 3.8)
project(legs_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install resources so $(find legs_description)/... resolves at runtime.
install(DIRECTORY urdf mujoco meshes config launch rviz
  DESTINATION share/${PROJECT_NAME})

# Python helper nodes, installed where `ros2 run` / launch executables are found.
install(PROGRAMS scripts/odom_to_tf.py scripts/sim_mirror.py scripts/sine_probe.py
  scripts/goto_position.py scripts/ping_bridge.py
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
