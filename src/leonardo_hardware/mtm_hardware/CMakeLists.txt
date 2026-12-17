
cmake_minimum_required(VERSION 3.28)

# ==============================================================================
# 项目配置
# ==============================================================================
project(mtm_hardware LANGUAGES CXX)

# C++ 标准：C++20
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# 编译选项
# ==============================================================================
option(MTM_HARDWARE_ENABLE_WARNINGS
    "Enable compiler warning options"
    ON
)

if(MTM_HARDWARE_ENABLE_WARNINGS)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        add_compile_options(
            -Wall
            -Wextra
            -Wpedantic
            -Wshadow
        )
    endif()
endif()

# ==============================================================================
# 依赖查找
# ==============================================================================
find_package(ament_cmake REQUIRED)

find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(fd_vendor REQUIRED)

# ==============================================================================
# 源文件
# ==============================================================================
set(MTM_HARDWARE_SOURCES
    src/base/fd_base_hardware_interface.cpp
    src/hands/fd_left_hardware_interface.cpp
    src/hands/fd_right_hardware_interface.cpp
)

# ==============================================================================
# 动态库构建
# ==============================================================================
add_library(${PROJECT_NAME} SHARED
    ${MTM_HARDWARE_SOURCES}
)

# 构建阶段别名，方便同一工程内部引用
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

# ==============================================================================
# C++ 编译特性
# ==============================================================================
target_compile_features(${PROJECT_NAME}
    PUBLIC
        cxx_std_20
)

set_target_properties(${PROJECT_NAME} PROPERTIES
    CXX_EXTENSIONS OFF
)

# ==============================================================================
# 头文件路径
# ==============================================================================
target_include_directories(${PROJECT_NAME}
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

# ==============================================================================
# 动态库符号导出
# ==============================================================================
target_compile_definitions(${PROJECT_NAME}
    PRIVATE
        MTM_HARDWARE_BUILDING_DLL
)

# ==============================================================================
# 依赖链接
# ==============================================================================

# 公共依赖：公共头文件中直接使用的依赖
target_link_libraries(${PROJECT_NAME}
    PUBLIC
        fd_vendor::fd_vendor
        hardware_interface::hardware_interface
        rclcpp::rclcpp
        rclcpp_lifecycle::rclcpp_lifecycle
)

# 私有依赖：只在源文件中使用
target_link_libraries(${PROJECT_NAME}
    PRIVATE
        pluginlib::pluginlib
)

# ==============================================================================
# 编译器选项
# ==============================================================================
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${PROJECT_NAME}
        PRIVATE
            -Wnon-virtual-dtor
            -Wold-style-cast
            -Woverloaded-virtual
    )
endif()

# ==============================================================================
# ROS 2 Pluginlib 插件导出
# ==============================================================================
pluginlib_export_plugin_description_file(
    hardware_interface
    mtm_hardware_plugin.xml
)

# ==============================================================================
# 安装动态库及导出目标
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
# 安装公共头文件
# ==============================================================================
install(
    DIRECTORY include/
    DESTINATION include
)

# ==============================================================================
# Ament 导出配置
# ==============================================================================

# 导出 CMake Target
ament_export_targets(
    export_${PROJECT_NAME}
    HAS_LIBRARY_TARGET
)

# 导出公共头文件目录
ament_export_include_directories(
    include
)

# 导出公共依赖
ament_export_dependencies(
    fd_vendor
    hardware_interface
    rclcpp
    rclcpp_lifecycle
)

# ==============================================================================
# ROS 2 包配置
# ==============================================================================
ament_package()
