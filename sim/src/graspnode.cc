#include <graspnode.h>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("grasp_node");
    arc::GraspNode graspNode(node);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
