cmake_minimum_required(VERSION 3.28)
project(leonardo_hardware)

# ==============================================================================
# 编译标准
# ==============================================================================

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# 查找依赖
# ==============================================================================

find_package(ament_cmake REQUIRED)

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_package(fd_vendor REQUIRED)

# ==============================================================================
# 生成共享库
# ==============================================================================

add_library(${PROJECT_NAME} SHARED

  # ----------------------------------------------------------------------------
  # Endoscopic Camera Manipulator (ECM)
  # ----------------------------------------------------------------------------
  src/endoscopic_camera_manipulator/ecm1_hardware_interface.cpp

  # ----------------------------------------------------------------------------
  # Master Tool Manipulator (Omega 7)
  # ----------------------------------------------------------------------------
  src/master_tool_manipulator/omega_7/base/omega7_base_hardware.cpp
  src/master_tool_manipulator/omega_7/hands/omega7_left_hardware.cpp
  src/master_tool_manipulator/omega_7/hands/omega7_right_hardware.cpp

  # ----------------------------------------------------------------------------
  # Patient Side Manipulator (PSM)
  # ----------------------------------------------------------------------------
  src/patient_side_manipulator/base/psm_base_hardware_interface.cpp
  src/patient_side_manipulator/psm/psm1_hardware_interface.cpp
  src/patient_side_manipulator/psm/psm2_hardware_interface.cpp
  src/patient_side_manipulator/psm/psm3_hardware_interface.cpp

  # ----------------------------------------------------------------------------
  # CAN通信
  # ----------------------------------------------------------------------------
  src/can_utils/can_bus.cpp
  src/can_utils/can_manager.cpp
  src/can_utils/psm_command_sender.cpp

)

# ==============================================================================
# 头文件目录
# ==============================================================================

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# ==============================================================================
# 编译宏
# ==============================================================================

target_compile_definitions(${PROJECT_NAME}
  PRIVATE
    LEONARDO_HARDWARE_BUILDING_DLL
)

# ==============================================================================
# 编译选项
# ==============================================================================

target_compile_options(${PROJECT_NAME}
  PRIVATE
    -Wall
    -Wextra
    -Wpedantic
)

# ==============================================================================
# ROS 2 依赖
# ==============================================================================

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  fd_vendor
)

# ==============================================================================
# 安装头文件
# ==============================================================================

install(
  DIRECTORY include/
  DESTINATION include
)

# ==============================================================================
# 安装共享库
# ==============================================================================

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# ==============================================================================
# 导出 ros2_control 硬件插件
# ==============================================================================

pluginlib_export_plugin_description_file(
  hardware_interface
  leonardo_hardware_plugin.xml
)

# ==============================================================================
# 导出依赖和目标
# ==============================================================================

ament_export_include_directories(include)

ament_export_libraries(${PROJECT_NAME})

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  fd_vendor
)

ament_export_targets(
  export_${PROJECT_NAME}
  HAS_LIBRARY_TARGET
)

# ==============================================================================
# 完成 ROS 2 包配置
# ==============================================================================

ament_package()