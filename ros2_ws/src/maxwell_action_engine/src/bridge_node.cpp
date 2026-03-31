#include <chrono>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "maxwell_msgs/msg/action_cmd.hpp"

using namespace std::chrono_literals;

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode()
  : Node("bridge_node")
  {
    this->declare_parameter<std::string>("action_name", "ready");
    this->declare_parameter<double>("delay_sec", 2.0);

    action_cmd_pub_ = this->create_publisher<maxwell_msgs::msg::ActionCmd>(
      "/action/cmd", 10);

    double delay = this->get_parameter("delay_sec").as_double();
    startup_timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(delay)),
      std::bind(&BridgeNode::on_startup_timer, this));

    param_cb_ = this->add_on_set_parameters_callback(
      std::bind(&BridgeNode::on_param_change, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(),
      "BridgeNode started, will send action after %.1f sec", delay);
  }

private:
  void on_startup_timer()
  {
    startup_timer_->cancel();

    std::string action_name = this->get_parameter("action_name").as_string();
    send_action(action_name);
  }

  rcl_interfaces::msg::SetParametersResult on_param_change(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto & param : params) {
      if (param.get_name() == "action_name" &&
        param.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
      {
        send_action(param.as_string());
      }
    }
    return result;
  }

  void send_action(const std::string & action_name)
  {
    auto msg = maxwell_msgs::msg::ActionCmd();
    msg.action_name = action_name;
    msg.trigger = true;
    action_cmd_pub_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Sent action: %s", action_name.c_str());
  }

  rclcpp::Publisher<maxwell_msgs::msg::ActionCmd>::SharedPtr action_cmd_pub_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
