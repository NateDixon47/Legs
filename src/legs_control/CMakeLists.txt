cmake_minimum_required(VERSION 3.8)
project(legs_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(utilities REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(legs_dynamics REQUIRED)
find_package(osqp REQUIRED)
find_package(ament_index_cpp REQUIRED)

add_executable(ik_node src/ik_node.cpp)
add_executable(torque_node src/torque_node.cpp)
add_executable(controller_node src/controller_node.cpp)
add_executable(traj_node src/traj_node.cpp)
add_executable(inverse_dynamics src/inverse_dynamics.cpp)
add_executable(wbc_node src/wbc_node.cpp src/wbc.cpp)
# Position-mode leg bench: the COMMAND path is analytic IK only, so no osqp and no QP.
# It does link legs_dynamics, but solely to LOG MuJoCo's g(q) beside the measured
# effort (see the GRAVITY LOGGING note in leg_bench_node.cpp) - nothing in the command
# path uses it. legs_dynamics pulls mujoco_vendor and eigen, not osqp. ament_index_cpp
# is for resolving the bench MJCF out of legs_description's share directory.
add_executable(leg_bench_node src/leg_bench_node.cpp)

# Single-motor pendulum test rig: gravity feedforward + PD, one joint, no IK and no
# dynamics library. Gravity here is m*g*r*sin(q) in closed form, which is the whole
# point of the rig -- a trustworthy gravity model, measured rather than taken from CAD.
add_executable(pendulum_node src/pendulum_node.cpp)


# trajectory_generator.hpp lives in THIS package's include/, so it needs an include
# path, not a find_package -- a package cannot depend on itself.
target_include_directories(traj_node PRIVATE include)
target_include_directories(inverse_dynamics PRIVATE include)
target_link_libraries(inverse_dynamics osqp::osqp)

# wbc.hpp lives in this package's include/, so it needs an include path.
# osqp::osqp carries its own include dir; Eigen arrives via legs_dynamics.
target_include_directories(wbc_node PRIVATE include)
target_link_libraries(wbc_node osqp::osqp)
ament_target_dependencies(wbc_node
  rclcpp
  utilities
  geometry_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  legs_dynamics)

ament_target_dependencies(traj_node
  rclcpp
  utilities
  geometry_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  legs_dynamics)


ament_target_dependencies(inverse_dynamics
  rclcpp
  utilities
  geometry_msgs
  std_msgs
  sensor_msgs
  nav_msgs
  legs_dynamics)


ament_target_dependencies(ik_node
  rclcpp
  utilities
  std_msgs
  sensor_msgs)


ament_target_dependencies(leg_bench_node
  rclcpp
  utilities
  std_msgs
  sensor_msgs
  legs_dynamics
  ament_index_cpp)


ament_target_dependencies(pendulum_node
  rclcpp
  std_msgs
  sensor_msgs)


ament_target_dependencies(torque_node
  rclcpp
  utilities
  std_msgs
  sensor_msgs
  nav_msgs
  legs_dynamics)


  ament_target_dependencies(controller_node
  rclcpp
  utilities
  std_msgs
  sensor_msgs
  nav_msgs
  legs_dynamics)

install(TARGETS ik_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS torque_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS controller_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS traj_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS inverse_dynamics
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS wbc_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS leg_bench_node
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS pendulum_node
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
