#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "maxwell_msgs/msg/walk_cmd.hpp"
#include "maxwell_msgs/msg/action_cmd.hpp"
#include "maxwell_msgs/msg/scan_cmd.hpp"

namespace maxwell_behavior
{

class TaskPerformer
{
public:
  virtual ~TaskPerformer() = default;

  virtual void publish_walk(float x, float y, float dir, bool enable) = 0;
  virtual void publish_action(const std::string & action_name, bool trigger = true) = 0;
  virtual void publish_scan(float yaw, float pitch, uint8_t state) = 0;
};

class Task
{
public:
  virtual ~Task() = default;
  virtual void perform(TaskPerformer & performer) = 0;
};

using TaskPtr = std::shared_ptr<Task>;
using TaskList = std::vector<TaskPtr>;

class WalkTask : public Task
{
public:
  WalkTask(float x, float y, float dir, bool enable)
  : x_(x), y_(y), dir_(dir), enable_(enable) {}

  void perform(TaskPerformer & performer) override
  {
    performer.publish_walk(x_, y_, dir_, enable_);
  }

private:
  float x_;
  float y_;
  float dir_;
  bool enable_;
};

class ActionTask : public Task
{
public:
  ActionTask(const std::string & action_name, bool trigger = true)
  : action_name_(action_name), trigger_(trigger) {}

  void perform(TaskPerformer & performer) override
  {
    performer.publish_action(action_name_, trigger_);
  }

private:
  std::string action_name_;
  bool trigger_;
};

class ScanTask : public Task
{
public:
  ScanTask(float yaw, float pitch)
  : yaw_(yaw), pitch_(pitch), state_(maxwell_msgs::msg::ScanCmd::HEAD_STATE_LOOKAT) {}

  explicit ScanTask(uint8_t state)
  : yaw_(0.0f), pitch_(0.0f), state_(state) {}

  void perform(TaskPerformer & performer) override
  {
    performer.publish_scan(yaw_, pitch_, state_);
  }

private:
  float yaw_;
  float pitch_;
  uint8_t state_;
};

}  // namespace maxwell_behavior
