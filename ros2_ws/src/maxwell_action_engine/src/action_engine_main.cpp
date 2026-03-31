#include "maxwell_action_engine/action_engine_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<maxwell_action_engine::ActionEngineNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
