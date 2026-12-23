
#include "leonardo_input_devices/foot_pedal/foot_pedal_node.hpp"
#include <cstdlib>
#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);

    try {

        auto node = std::make_shared<leonardo_input_devices::FootPedalNode>();

        RCLCPP_INFO(node->get_logger(), "Foot pedal node is running.");

        rclcpp::spin(node);

        // spin() 返回后检查是否由设备故障触发退出。
        const bool failed = node->hasFailed();

        // 释放节点及其设备资源。
        node.reset();

        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }

        return failed ? EXIT_FAILURE : EXIT_SUCCESS;

    } catch (const std::exception &e) {

        RCLCPP_FATAL(rclcpp::get_logger("foot_pedal_node"), "脚踏板节点启动失败: %s", e.what());

        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }

        return EXIT_FAILURE;
    }
}
