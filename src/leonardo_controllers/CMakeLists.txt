cmake_minimum_required(VERSION 3.28)
project(leonardo_controllers)

# ============================================================
# 编译标准
# ============================================================

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ============================================================
# 查找依赖
# ============================================================

find_package(ament_cmake REQUIRED)

find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

# ============================================================
# 生成共享库
# ============================================================

add_library(${PROJECT_NAME} SHARED

  src/endoscopic_camera_manipulator/ecm1_controller.cpp

  src/master_tool_manipulator/omega_7/base/omega7_base_state_controller.cpp

  src/master_tool_manipulator/omega_7/hands/omega7_left_state_controller.cpp

  src/master_tool_manipulator/omega_7/hands/omega7_right_state_controller.cpp

  src/patient_side_manipulator/base/psm_base_controller.cpp

  src/patient_side_manipulator/psm/psm1_controller.cpp

  src/patient_side_manipulator/psm/psm2_controller.cpp

  src/patient_side_manipulator/psm/psm3_controller.cpp

  src/teleop_controllers/teleop_command_router/teleop_command_router.cpp
)

# ============================================================
# 头文件目录
# ============================================================

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ============================================================
# 编译定义
# ============================================================

target_compile_definitions(${PROJECT_NAME}
  PRIVATE
    LEONARDO_CONTROLLERS_BUILDING_DLL
)

# ============================================================
# 编译选项
# ============================================================

target_compile_options(${PROJECT_NAME}
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# ============================================================
# ROS 2 依赖
# ============================================================

ament_target_dependencies(${PROJECT_NAME}
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

# ============================================================
# Pluginlib 插件描述文件
# ============================================================

pluginlib_export_plugin_description_file(
  controller_interface
  leonardo_controllers_plugin.xml
)

# ============================================================
# 安装共享库
# ============================================================

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# ============================================================
# 安装头文件
# ============================================================

install(
  DIRECTORY include/
  DESTINATION include
)

# ============================================================
# 导出目标及依赖
# ============================================================

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

ament_export_dependencies(
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

# ============================================================
# 完成 ament 包配置
# ============================================================

ament_package()
