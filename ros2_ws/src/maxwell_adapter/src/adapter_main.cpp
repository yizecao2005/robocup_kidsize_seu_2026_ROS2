/**
 * @file adapter_main.cpp
 * @brief MADT ROS2节点主入口
 */

#include <rclcpp/rclcpp.hpp>
#include "adapter/adapter_node.hpp"

int main(int argc, char *argv[])
{
    // 初始化ROS2
    rclcpp::init(argc, argv);
    
    // 创建Adapter节点
    auto node = std::make_shared<adapter::AdapterNode>();
    
    RCLCPP_INFO(node->get_logger(), "Adapter Node started");
    
    // 运行节点
    rclcpp::spin(node);
    
    // 关闭ROS2
    rclcpp::shutdown();
    
    return 0;
}
