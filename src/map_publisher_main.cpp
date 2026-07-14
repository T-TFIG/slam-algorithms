#include "cartographer_reinvented/map_publisher_node.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<cartographer_reinvented::MapPublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
