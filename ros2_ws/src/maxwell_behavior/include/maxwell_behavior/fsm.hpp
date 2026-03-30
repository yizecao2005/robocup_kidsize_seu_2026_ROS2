#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <stdexcept>

#include "maxwell_behavior/fsm_state.hpp"
#include "maxwell_behavior/fsm_context.hpp"

namespace maxwell_behavior
{

class FSM
{
public:
  explicit FSM(FSMContext & ctx)
  : ctx_(ctx)
  {
    ctx_.attach_fsm(this);
  }

  void add_state(const std::shared_ptr<FSMState> & state)
  {
    states_[state->name()] = state;
  }

  void set_initial_state(const std::string & state_name)
  {
    auto it = states_.find(state_name);
    if (it == states_.end()) {
      throw std::runtime_error("Initial state not found: " + state_name);
    }

    current_state_ = it->second;
    current_state_->on_enter(ctx_);
  }

  const std::string current_state_name() const
  {
    if (!current_state_) {
      return "none";
    }
    return current_state_->name();
  }

  void trans(const std::string & next_state_name)
  {
    if (!current_state_) {
      throw std::runtime_error("FSM current state is null");
    }

    if (current_state_->name() == next_state_name) {
      return;
    }

    auto it = states_.find(next_state_name);
    if (it == states_.end()) {
      throw std::runtime_error("Transition target state not found: " + next_state_name);
    }

    RCLCPP_INFO(
      ctx_.node()->get_logger(),
      "FSM transition: %s -> %s",
      current_state_->name().c_str(),
      next_state_name.c_str());

    current_state_->on_exit(ctx_);
    current_state_ = it->second;
    current_state_->on_enter(ctx_);
  }

  TaskList tick()
  {
    if (!current_state_) {
      throw std::runtime_error("FSM current state is null when tick()");
    }

    TaskList tasks;
    ctx_.clear_requested_transition();

    current_state_->on_tick(ctx_, tasks);

    if (ctx_.has_requested_transition()) {
      trans(ctx_.requested_state());
      ctx_.clear_requested_transition();
    }

    return tasks;
  }

private:
  FSMContext & ctx_;
  std::unordered_map<std::string, std::shared_ptr<FSMState>> states_;
  std::shared_ptr<FSMState> current_state_;
};

}  // namespace maxwell_behavior

