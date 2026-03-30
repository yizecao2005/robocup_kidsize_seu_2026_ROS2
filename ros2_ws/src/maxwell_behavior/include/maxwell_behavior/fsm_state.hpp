#pragma once

#include <string>

#include "maxwell_behavior/task.hpp"

namespace maxwell_behavior
{

class FSMContext;

class FSMState
{
public:
  explicit FSMState(const std::string & name) : name_(name) {}
  virtual ~FSMState() = default;

  const std::string & name() const { return name_; }

  virtual void on_enter(FSMContext & ctx) {}
  virtual void on_tick(FSMContext & ctx, TaskList & tasks) = 0;
  virtual void on_exit(FSMContext & ctx) {}

private:
  std::string name_;
};

}  // namespace maxwell_behavior
