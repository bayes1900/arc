#include <manipulation.h>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("grasp_node");
    arc::ManipulationNode graspNode(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
