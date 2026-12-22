cmake_minimum_required(VERSION 3.8)
project(omega7_plugin_test)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)

add_executable(plugin_test src/plugin_test.cpp)

ament_target_dependencies(plugin_test
  rclcpp
  pluginlib
  hardware_interface
)

install(TARGETS plugin_test
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
