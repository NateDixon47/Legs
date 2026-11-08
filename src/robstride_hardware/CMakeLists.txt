cmake_minimum_required(VERSION 3.8)
project(robstride_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
# The SDK's colcon package is named robstride_sdk, but its CMake package and
# exported target are both named robstride.
find_package(robstride REQUIRED)

add_library(robstride_hardware SHARED src/robstride_system.cpp)
target_compile_features(robstride_hardware PUBLIC cxx_std_17)
target_include_directories(robstride_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(robstride_hardware PUBLIC hardware_interface pluginlib rclcpp)
target_link_libraries(robstride_hardware PUBLIC robstride::robstride)

# Makes the plugin discoverable. The first argument is the package that provides the
# base class (hardware_interface), not pluginlib.
pluginlib_export_plugin_description_file(hardware_interface robstride_hardware.xml)
install(TARGETS robstride_hardware
  EXPORT export_robstride_hardware
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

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

ament_export_targets(export_robstride_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp robstride)

ament_package()
