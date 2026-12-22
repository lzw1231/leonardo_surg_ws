#include <exception>
#include <iostream>

#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_loader.hpp>

int main()
{
    try {
        pluginlib::ClassLoader<hardware_interface::SystemInterface> loader(
            "hardware_interface",
            "hardware_interface::SystemInterface");

        std::cout << "========== Omega 7 Plugin Test ==========" << std::endl;

        auto left = loader.createSharedInstance(
            "leonardo_hardware/Omega7LeftHardware");

        if (!left) {
            std::cerr << "[FAILED] Left plugin instance is null." << std::endl;
            return 1;
        }

        std::cout << "[SUCCESS] Omega7LeftHardware loaded." << std::endl;

        auto right = loader.createSharedInstance(
            "leonardo_hardware/Omega7RightHardware");

        if (!right) {
            std::cerr << "[FAILED] Right plugin instance is null." << std::endl;
            return 1;
        }

        std::cout << "[SUCCESS] Omega7RightHardware loaded." << std::endl;
        std::cout << "========== All Plugins Loaded Successfully ==========" << std::endl;

    } catch (const std::exception & e) {
        std::cerr << "[FAILED] " << e.what() << std::endl;
        return 1;
    }

    return 0;
}
