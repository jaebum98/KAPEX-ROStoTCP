#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ros_to_tcp/ros_to_tcp_bridge.hpp"

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("ros_to_tcp_node");
    RosToTcpBridge bridge(node);

    const auto config_path =
        ament_index_cpp::get_package_share_directory("ros_to_tcp") + "/config.json";
    if (bridge.loadConfig(config_path) != 0) {
        rclcpp::shutdown();
        return 1;
    }

    rclcpp::Rate loop_rate(10);
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        bridge.update();
        loop_rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
