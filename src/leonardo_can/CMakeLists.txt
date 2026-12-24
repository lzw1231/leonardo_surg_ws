cmake_minimum_required(VERSION 3.28)

project(leonardo_can)

# ============================================================
# 编译配置
# ============================================================

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    add_compile_options(
        -Wall
        -Wextra
        -Wpedantic
    )
endif()

# ============================================================
# 查找依赖
# ============================================================

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

# ============================================================
# CAN 节点可执行程序
# ============================================================

add_executable(
    leonardo_can_node
    src/main.cpp
    src/leonardo_can_node.cpp
)

target_include_directories(
    leonardo_can_node
    PRIVATE
        include
)

ament_target_dependencies(
    leonardo_can_node
    rclcpp
)

# ============================================================
# 安装可执行程序
# ============================================================

install(
    TARGETS leonardo_can_node
    DESTINATION lib/${PROJECT_NAME}
)

# ============================================================
# 安装头文件
# ============================================================

install(
    DIRECTORY include/
    DESTINATION include
)

# ============================================================
# 导出依赖
# ============================================================

ament_export_include_directories(include)

ament_export_dependencies(rclcpp)

ament_package()