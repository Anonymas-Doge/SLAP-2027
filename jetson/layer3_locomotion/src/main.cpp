#include <exception>
#include <memory>

#include "layer3_locomotion/layer3_manager.hpp"


int main(const int argc, char** argv) {

    rclcpp::init(argc, argv);
    int exit_code = 0;

    try {
        rclcpp::spin(std::make_shared<quadruped::locomotion::Layer3Node>());
    }
    catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("layer3"), "Layer 3 failed: %s", e.what());
        exit_code = 1;
    }

    rclcpp::shutdown();
    return exit_code;
}
