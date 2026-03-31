#pragma once

#include <atomic>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "maxwell_msgs/msg/action_cmd.hpp"
#include "maxwell_common/robot/robot.hpp"
#include "maxwell_common/robot/robot_define.hpp"
#include "maxwell_common/math/math.hpp"

namespace maxwell_action_engine
{

class ActionEngineNode : public rclcpp::Node
{
public:
  explicit ActionEngineNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // ==================== callbacks ====================
  void on_action_cmd(const maxwell_msgs::msg::ActionCmd::SharedPtr msg);
  void on_joint_states(const sensor_msgs::msg::JointState::SharedPtr msg);
  void on_publish_timer();

  // ==================== action execution ====================

  // Decompose action_name into keyframe sequence, pre-compute full trajectory
  bool prepare_trajectory(const std::string & action_name);

  // Linear interpolation between two pose maps in Cartesian/Euler space
  std::vector<std::map<robot::robot_motion, robot::robot_pose>> interpolate_poses(
    std::map<robot::robot_motion, robot::robot_pose> & pos1,
    std::map<robot::robot_motion, robot::robot_pose> & pos2,
    int act_time);

  // Inverse kinematics: pose -> joint angles (radians, keyed by joint name)
  bool compute_ik(
    const std::map<robot::robot_motion, robot::robot_pose> & pose,
    std::map<std::string, double> & joint_degs);

  // Generate linear interpolation frames from 'from' to 'to' over 'steps' steps,
  // and append to trajectory_queue_
  void interpolate_joints(
    const std::map<std::string, double> & from,
    const std::map<std::string, double> & to,
    int steps);

  // Build a JointState message from joint angle map
  sensor_msgs::msg::JointState make_joint_state(
    const std::map<std::string, double> & joint_degs);

  // ==================== subscribers ====================
  rclcpp::Subscription<maxwell_msgs::msg::ActionCmd>::SharedPtr action_cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;

  // ==================== publishers ====================
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr action_finished_pub_;

  // ==================== timer ====================
  rclcpp::TimerBase::SharedPtr publish_timer_;

  // ==================== state ====================
  std::atomic_bool in_action_{false};

  // Latest joint positions from /joint_states (radians, keyed by joint name)
  std::map<std::string, double> current_degs_;
  std::mutex current_degs_mutex_;

  // Pre-computed trajectory frames (each is a map of joint_name -> radians)
  std::deque<std::map<std::string, double>> trajectory_queue_;
  std::mutex trajectory_mutex_;

  // Body joint names (the 16 body joints that action engine controls)
  const std::vector<std::string> body_joint_names_ = {
    "jrshoulder1", "jrelbow",
    "jlshoulder1", "jlelbow",
    "jrhip3", "jrhip2", "jrhip1", "jrknee", "jrankle2", "jrankle1",
    "jlhip3", "jlhip2", "jlhip1", "jlknee", "jlankle2", "jlankle1"
  };

  double control_rate_;
};

}  // namespace maxwell_action_engine
