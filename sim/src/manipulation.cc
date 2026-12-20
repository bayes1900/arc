#include <manipulation.h>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("grasp_node");
    try {
        arc::ManipulationNode graspNode(node);
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_FATAL(node->get_logger(), "grasp node failed: %s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}