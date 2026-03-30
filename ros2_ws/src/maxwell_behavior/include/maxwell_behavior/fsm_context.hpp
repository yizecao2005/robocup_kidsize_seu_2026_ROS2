#pragma once

#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>

#include "rclcpp/rclcpp.hpp"
#include "maxwell_msgs/msg/world_state.hpp"
#include "maxwell_behavior/task.hpp"

namespace maxwell_behavior
{

class FSM;
class FSMState;

class FSMContext
{
public:
  explicit FSMContext(rclcpp::Node * node)
  : node_(node) {}

  rclcpp::Node * node() { return node_; }
  const rclcpp::Node * node() const { return node_; }

  maxwell_msgs::msg::WorldState & ws() { return world_state_; }
  const maxwell_msgs::msg::WorldState & ws() const { return world_state_; }

  void set_world_state(const maxwell_msgs::msg::WorldState & ws)
  {
    world_state_ = ws;
  }

  void attach_fsm(FSM * fsm)
  {
    fsm_ = fsm;
  }

  void request_transition(const std::string & next_state)
  {
    requested_state_ = next_state;
  }

  bool has_requested_transition() const
  {
    return !requested_state_.empty();
  }

  const std::string & requested_state() const
  {
    return requested_state_;
  }

  void clear_requested_transition()
  {
    requested_state_.clear();
  }

  bool is_ball_aligned() const
  {
    return (world_state_.ball_forward >= align_forward_min &&
            world_state_.ball_forward <= align_forward_max &&
            std::fabs(world_state_.ball_lateral) <= align_lateral_abs_max &&
            std::fabs(world_state_.ball_dir_deg) <= align_dir_abs_max_deg);
  }

  float corrected_turn_deg(double dir_deg) const
  {
    if (dir_deg > max_turn_deg) return static_cast<float>(max_turn_deg);
    if (dir_deg < -max_turn_deg) return static_cast<float>(-max_turn_deg);
    return static_cast<float>(dir_deg);
  }

public:
  // ====== 运行态变量 ======
  bool have_state{false};
  int ball_lost_count{0};

  bool kick_executing{false};
  bool kick_triggered{false};
  rclcpp::Time kick_start_time{0, 0, RCL_ROS_TIME};

  bool getup_executing{false};
  bool getup_triggered{false};
  rclcpp::Time getup_start_time{0, 0, RCL_ROS_TIME};

  rclcpp::Time last_state_time{0, 0, RCL_ROS_TIME};

  // ====== 参数 ======
  int ball_lost_tolerance{3};

  double search_to_goto_dir_threshold_deg{60.0};
  double goto_turn_only_dir_threshold_deg{20.0};
  double goto_walk_turn_dir_threshold_deg{5.0};
  double goto_to_align_distance_threshold{0.35};

  double align_forward_min{0.14};
  double align_forward_max{0.20};
  double align_lateral_abs_max{0.03};
  double align_dir_abs_max_deg{10.0};

  double kick_hold_sec{1.2};
  double getup_hold_sec{1.2};

  bool require_goal_alignment{false};
  bool prefer_dribble_when_goal_not_visible{false};

  double max_turn_deg{15.0};

private:
  rclcpp::Node * node_{nullptr};
  FSM * fsm_{nullptr};
  maxwell_msgs::msg::WorldState world_state_;
  std::string requested_state_;
};

}  // namespace maxwell_behavior
