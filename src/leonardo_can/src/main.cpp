#include "leonardo_can/leonardo_can_node.hpp"
#include <cstdlib>
#include <exception>
#include <memory>
#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv) {

    rclcpp::init(argc, argv);

    try {

        {
            // 创建检查节点。
            // 节点构造过程中会立即检查全部 CAN 网络接口。
            auto node = std::make_shared<leonardo_can::LeonardoCanNode>();

            RCLCPP_INFO(node->get_logger(), "Leonardo CAN environment validation completed successfully.");
        }

        // 检查成功，正常退出。
        rclcpp::shutdown();

        return EXIT_SUCCESS;

    } catch (const std::exception &exception) {

        RCLCPP_FATAL(rclcpp::get_logger("leonardo_can_node"), "Leonardo CAN environment validation failed: %s",
                     exception.what());

        rclcpp::shutdown();

        return EXIT_FAILURE;
    }
}