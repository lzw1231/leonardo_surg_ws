cmake_minimum_required(VERSION 3.28)
project(mtm_hardware LANGUAGES CXX)

# 本包的公共头文件和实现统一采用 C++20。
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MTM_HARDWARE_ENABLE_WARNINGS "启用额外编译警告" ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(fd_vendor REQUIRED)

set(MTM_HARDWARE_SOURCES
  src/base/fd_base_hardware_interface.cpp
  src/hands/fd_left_hardware_interface.cpp
  src/hands/fd_right_hardware_interface.cpp
)

add_library(${PROJECT_NAME} SHARED ${MTM_HARDWARE_SOURCES})
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_20)
set_target_properties(${PROJECT_NAME} PROPERTIES
  CXX_EXTENSIONS OFF
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN ON
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_definitions(${PROJECT_NAME} PRIVATE MTM_HARDWARE_BUILDING_DLL)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
    fd_vendor::fd_vendor
    hardware_interface::hardware_interface
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
  PRIVATE
    pluginlib::pluginlib
)

if(MTM_HARDWARE_ENABLE_WARNINGS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow
    -Wnon-virtual-dtor -Wold-style-cast -Woverloaded-virtual
  )
endif()

# 将插件描述文件注册到 hardware_interface 的 pluginlib 索引中。
pluginlib_export_plugin_description_file(hardware_interface mtm_hardware_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  fd_vendor
  hardware_interface
  rclcpp
  rclcpp_lifecycle
)

ament_package()