
# ==============================================================================
# mtm_controllers
# ==============================================================================
cmake_minimum_required(VERSION 3.28)
project(mtm_controllers)

# ==============================================================================
# 依赖查找
# ==============================================================================

find_package(ament_cmake REQUIRED)

# ROS 2 核心控制器依赖
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Eigen
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)


# ==============================================================================
# 源文件
# ==============================================================================

set(MTM_CONTROLLERS_SOURCES

    # 公共基类
    src/base/fd_base_ee_controller.cpp

    # 左手控制器
    src/hands/fd_left_ee_controller.cpp

    # 右手控制器
    src/hands/fd_right_ee_controller.cpp
)

# ==============================================================================
# 共享库
# ==============================================================================

add_library(${PROJECT_NAME} SHARED
    ${MTM_CONTROLLERS_SOURCES}
)

# ==============================================================================
# C++ 编译标准
# ==============================================================================

target_compile_features(${PROJECT_NAME}
    PUBLIC
        cxx_std_20
)

set_target_properties(${PROJECT_NAME} PROPERTIES
    CXX_EXTENSIONS OFF
)

# ==============================================================================
# 头文件搜索路径
# ==============================================================================

target_include_directories(${PROJECT_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# ==============================================================================
# 编译选项
# ==============================================================================

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME}
        PRIVATE
            -Wall
            -Wextra
    )
endif()

# ==============================================================================
# 编译宏定义
# ==============================================================================

target_compile_definitions(${PROJECT_NAME}
    PRIVATE
        MTM_CONTROLLERS_BUILDING_DLL
        PLUGINLIB__DISABLE_BOOST_FUNCTIONS
)

# ==============================================================================
# 链接依赖
# ==============================================================================

target_link_libraries(${PROJECT_NAME}
    PUBLIC
        # 公共头文件中使用的依赖
        controller_interface::controller_interface
        hardware_interface::hardware_interface
        rclcpp::rclcpp
        rclcpp_lifecycle::rclcpp_lifecycle
        Eigen3::Eigen

    PRIVATE
        # 仅插件实现内部使用
        pluginlib::pluginlib
)

# ==============================================================================
# pluginlib 插件注册
# ==============================================================================

pluginlib_export_plugin_description_file(controller_interface mtm_controllers_plugin.xml)

# ==============================================================================
# 安装共享库
# ==============================================================================

install(
    TARGETS ${PROJECT_NAME}
    EXPORT export_${PROJECT_NAME}

    RUNTIME DESTINATION bin
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib

    INCLUDES DESTINATION include
)

# ==============================================================================
# 安装头文件
# ==============================================================================

install(
    DIRECTORY include/
    DESTINATION include
)

# ==============================================================================
# 导出 CMake Targets
# ==============================================================================

ament_export_targets(
    export_${PROJECT_NAME}
    HAS_LIBRARY_TARGET
)

# ==============================================================================
# 导出公共依赖
# ==============================================================================

ament_export_dependencies(
    controller_interface
    hardware_interface
    rclcpp
    rclcpp_lifecycle
    eigen3_cmake_module
    Eigen3
)

# ==============================================================================
# 完成
# ==============================================================================

ament_package()
