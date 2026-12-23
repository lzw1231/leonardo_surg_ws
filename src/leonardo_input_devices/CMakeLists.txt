cmake_minimum_required(VERSION 3.28)
project(leonardo_input_devices)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)

# 查找 libevdev
pkg_check_modules(LIBEVDEV REQUIRED IMPORTED_TARGET libevdev)

# 脚踏板节点
add_executable(foot_pedal_node
    src/foot_pedal/foot_pedal_node.cpp
    src/foot_pedal/main.cpp
)

target_include_directories(foot_pedal_node
    PRIVATE
        include
)

ament_target_dependencies(foot_pedal_node
    rclcpp
    std_msgs
)

target_link_libraries(foot_pedal_node
    PkgConfig::LIBEVDEV
)

# 安装头文件
install(DIRECTORY include/
    DESTINATION include
)

# 安装可执行文件
install(TARGETS foot_pedal_node
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()