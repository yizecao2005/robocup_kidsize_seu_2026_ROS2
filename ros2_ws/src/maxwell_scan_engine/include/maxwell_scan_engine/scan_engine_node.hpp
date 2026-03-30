#pragma once

#include <atomic>
#include <array>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "maxwell_msgs/msg/scan_cmd.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

namespace maxwell_scan_engine
{

enum Head_State
{
  HEAD_STATE_LOOKAT,
  HEAD_STATE_SEARCH_BALL,
  HEAD_STATE_SEARCH_POST,
  HEAD_STATE_TRACK_BALL
};

class ScanEngineNode : public rclcpp::Node
{
public:
  ScanEngineNode();
  ~ScanEngineNode() override = default;

  void set_params(float yaw, float pitch, Head_State state);

  std::atomic_bool search_ball_end_{false};
  std::atomic_bool search_post_end_{true};
  float lost_yaw_{0.0f};
  float lost_pitch_{0.0f};
  std::array<float, 2> head_init_deg_{};
  std::array<float, 2> pitch_range_{};
  std::array<float, 2> yaw_range_{};

private:
  void on_scan_cmd(const maxwell_msgs::msg::ScanCmd::SharedPtr msg);
  void run();
  void publish_head_joint_commands(float yaw_deg, float pitch_deg);

  rclcpp::Subscription<maxwell_msgs::msg::ScanCmd>::SharedPtr scan_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool is_alive_{true};
  float yaw_{0.0f};
  float pitch_{0.0f};
  std::atomic_int head_state_{HEAD_STATE_LOOKAT};
  const float search_post_div_ = 0.8f;
  std::vector<std::array<float, 2>> ball_search_table_;
  std::mutex param_mtx_;
  std::size_t ball_search_index_{0};
  std::size_t ball_search_tick_counter_{0};
  std::size_t post_search_tick_counter_{0};
  std::vector<std::array<float, 2>> post_search_table_;
  std::size_t post_search_index_{0};
  Head_State last_head_state_{HEAD_STATE_LOOKAT};
  float post_yaw_{90.0f};
  int post_stage_{0};
  std::string yaw_joint_name_{"jhead1"};
  std::string pitch_joint_name_{"jhead2"};
  bool joint_state_in_degrees_{false};
};

}  // namespace maxwell_scan_engine
