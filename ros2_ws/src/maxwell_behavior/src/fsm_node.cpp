#include <chrono>
#include <cstdint>
#include <cmath>
#include <memory>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "maxwell_msgs/msg/world_state.hpp"
#include "maxwell_msgs/msg/walk_cmd.hpp"
#include "maxwell_msgs/msg/action_cmd.hpp"
#include "maxwell_msgs/msg/scan_cmd.hpp"

#include "maxwell_behavior/task.hpp"
#include "maxwell_behavior/fsm.hpp"
#include "maxwell_behavior/fsm_context.hpp"
#include "maxwell_behavior/fsm_state.hpp"

using namespace std::chrono_literals;
using maxwell_behavior::TaskList;
using maxwell_behavior::WalkTask;
using maxwell_behavior::ActionTask;
using maxwell_behavior::ScanTask;
using maxwell_behavior::FSMState;
using maxwell_behavior::FSMContext;
using maxwell_behavior::FSM;
using maxwell_behavior::TaskPerformer;

namespace
{
constexpr float kScanInitYaw = 0.0f;
constexpr float kScanInitPitch = 30.0f;
constexpr float kScanLookDownPitch = 60.0f;

class ReadyState : public FSMState
{
public:
  ReadyState() : FSMState("ready") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    if (ctx.ws().fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 0.0f, false));
    tasks.push_back(std::make_shared<ScanTask>(kScanInitYaw, kScanInitPitch));

    // 原版 ready 更像过渡态
    ctx.request_transition("search_ball");
  }
};

class SearchBallState : public FSMState
{
public:
  SearchBallState() : FSMState("search_ball") {}

  void on_enter(FSMContext & ctx) override
  {
    (void)ctx;
  }
  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    RCLCPP_INFO(
      ctx.node()->get_logger(),
      "[SearchBallState] ball_seen=%d dir=%.1f threshold=%.1f",
      ws.ball_seen,
      ws.ball_dir_deg,
      ctx.search_to_goto_dir_threshold_deg);

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (ws.localization_time) {
      ctx.request_transition("sl");
      return;
    }

    if (ws.ball_seen) {
      const double dir = ws.ball_dir_deg;
      if (std::fabs(dir) < ctx.search_to_goto_dir_threshold_deg) {
        RCLCPP_INFO(ctx.node()->get_logger(), "[SearchBallState] request -> goto_ball");
        ctx.request_transition("goto_ball");
        return;
      }

      tasks.push_back(std::make_shared<ScanTask>(
        maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_BALL));
      tasks.push_back(std::make_shared<WalkTask>(
        0.0f, 0.0f, ctx.corrected_turn_deg(dir), true));
      return;
    }

    tasks.push_back(std::make_shared<ScanTask>(
      maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_BALL));
    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 10.0f, true));
  }
};

class GotoBallState : public FSMState
{
public:
  GotoBallState() : FSMState("goto_ball") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (ws.localization_time) {
      ctx.request_transition("sl");
      return;
    }

    if (!ws.ball_seen) {
      ctx.request_transition("search_ball");
      return;
    }

    if (ws.ball_distance <= ctx.goto_to_align_distance_threshold) {
      ctx.request_transition("align_ball");
      return;
    }

    tasks.push_back(std::make_shared<ScanTask>(kScanInitYaw, kScanInitPitch));

    if (std::fabs(ws.ball_dir_deg) > ctx.goto_turn_only_dir_threshold_deg) {
      tasks.push_back(std::make_shared<WalkTask>(
        0.0f, 0.0f, ctx.corrected_turn_deg(ws.ball_dir_deg), true));
      return;
    }

    if (std::fabs(ws.ball_dir_deg) > ctx.goto_walk_turn_dir_threshold_deg) {
      float x = (ws.ball_distance > 0.8) ? 0.04f : 0.025f;
      tasks.push_back(std::make_shared<WalkTask>(
        x, 0.0f, ctx.corrected_turn_deg(ws.ball_dir_deg), true));
      return;
    }

    float x = 0.025f;
    if (ws.ball_distance > 1.0) {
      x = 0.04f;
    } else if (ws.ball_distance > 0.6) {
      x = 0.03f;
    }

    tasks.push_back(std::make_shared<WalkTask>(x, 0.0f, 0.0f, true));
  }
};

class AlignBallState : public FSMState
{
public:
  AlignBallState() : FSMState("align_ball") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (!ws.ball_seen) {
      ctx.request_transition("search_ball");
      return;
    }

    if (ws.localization_time) {
      ctx.request_transition("sl");
      return;
    }

    if (ctx.is_ball_aligned()) {
      if (ctx.prefer_dribble_when_goal_not_visible && !ws.opp_post_seen) {
        ctx.request_transition("dribble");
      } else if (ctx.require_goal_alignment && !ws.facing_opp_goal_between_posts) {
        ctx.request_transition("align_goal");
      } else {
        ctx.request_transition("kick_ball");
      }
      return;
    }

    tasks.push_back(std::make_shared<ScanTask>(0.0f, kScanLookDownPitch));

    if (std::fabs(ws.ball_dir_deg) > ctx.align_dir_abs_max_deg) {
      tasks.push_back(std::make_shared<WalkTask>(
        0.0f, 0.0f, ctx.corrected_turn_deg(ws.ball_dir_deg), true));
      return;
    }

    if (ws.ball_forward > ctx.align_forward_max) {
      tasks.push_back(std::make_shared<WalkTask>(0.01f, 0.0f, 0.0f, true));
      return;
    }

    if (ws.ball_forward < ctx.align_forward_min) {
      tasks.push_back(std::make_shared<WalkTask>(-0.01f, 0.0f, 0.0f, true));
      return;
    }

    if (ws.ball_lateral > ctx.align_lateral_abs_max) {
      tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.01f, 0.0f, true));
      return;
    }

    if (ws.ball_lateral < -ctx.align_lateral_abs_max) {
      tasks.push_back(std::make_shared<WalkTask>(0.0f, -0.01f, 0.0f, true));
      return;
    }

    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 0.0f, false));
  }
};

class AlignGoalState : public FSMState
{
public:
  AlignGoalState() : FSMState("align_goal") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (!ws.ball_seen) {
      ctx.request_transition("search_ball");
      return;
    }

    if (!ctx.is_ball_aligned()) {
      ctx.request_transition("align_ball");
      return;
    }

    if (!ws.opp_post_seen) {
      tasks.push_back(std::make_shared<ScanTask>(
        maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_POST));
      tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 10.0f, true));
      return;
    }

    if (ws.facing_opp_goal_between_posts) {
      ctx.request_transition("kick_ball");
      return;
    }

    const double goal_center_dir =
      0.5 * (ws.opp_post_left_dir_deg + ws.opp_post_right_dir_deg);

    tasks.push_back(std::make_shared<ScanTask>(
      maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_POST));
    tasks.push_back(std::make_shared<WalkTask>(
      0.0f, 0.0f, ctx.corrected_turn_deg(goal_center_dir), true));
  }
};

class KickBallState : public FSMState
{
public:
  KickBallState() : FSMState("kick_ball") {}

  void on_enter(FSMContext & ctx) override
  {
    ctx.kick_executing = true;
    ctx.kick_triggered = false;
  }

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (!ws.ball_seen) {
      ctx.request_transition("search_ball");
      return;
    }

    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 0.0f, false));
    tasks.push_back(std::make_shared<ScanTask>(0.0f, kScanLookDownPitch));

    if (!ctx.kick_triggered) {
      tasks.push_back(std::make_shared<ActionTask>("left_little_kick", true));
      ctx.kick_triggered = true;
      ctx.kick_start_time = ctx.node()->now();
      return;
    }

    const double dt = (ctx.node()->now() - ctx.kick_start_time).seconds();
    if (dt >= ctx.kick_hold_sec) {
      ctx.kick_executing = false;
      ctx.kick_triggered = false;
      ctx.request_transition("search_ball");
    }
  }
};

class DribbleState : public FSMState
{
public:
  DribbleState() : FSMState("dribble") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    if (ws.localization_time) {
      ctx.request_transition("sl");
      return;
    }

    if (!ws.ball_seen) {
      ctx.request_transition("search_ball");
      return;
    }

    tasks.push_back(std::make_shared<ScanTask>(0.0f, kScanLookDownPitch));

    if (std::fabs(ws.ball_lateral) > ctx.align_lateral_abs_max) {
      float y = (ws.ball_lateral > 0.0) ? 0.01f : -0.01f;
      tasks.push_back(std::make_shared<WalkTask>(0.0f, y, 0.0f, true));
    } else {
      tasks.push_back(std::make_shared<WalkTask>(0.02f, 0.0f, 0.0f, true));
    }
  }
};

class SLState : public FSMState
{
public:
  SLState() : FSMState("sl") {}

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    if (ws.fall_direction != 0) {
      ctx.request_transition("get_up");
      return;
    }

    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 0.0f, false));
    tasks.push_back(std::make_shared<ScanTask>(
      maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_POST));

    if (ws.opp_post_seen) {
      ctx.request_transition("search_ball");
    }
  }
};

class GetUpState : public FSMState
{
public:
  GetUpState() : FSMState("get_up") {}

  void on_enter(FSMContext & ctx) override
  {
    ctx.getup_executing = true;
    ctx.getup_triggered = false;
  }

  void on_tick(FSMContext & ctx, TaskList & tasks) override
  {
    const auto & ws = ctx.ws();

    tasks.push_back(std::make_shared<WalkTask>(0.0f, 0.0f, 0.0f, false));
    tasks.push_back(std::make_shared<ScanTask>(kScanInitYaw, kScanInitPitch));

    if (!ctx.getup_triggered) {
      std::string action = "front_getup";
      if (ws.fall_direction > 0) {
        action = "front_getup";
      } else if (ws.fall_direction < 0) {
        action = "back_getup";
      }

      tasks.push_back(std::make_shared<ActionTask>(action, true));
      ctx.getup_triggered = true;
      ctx.getup_start_time = ctx.node()->now();
      return;
    }

    const double dt = (ctx.node()->now() - ctx.getup_start_time).seconds();
    if (dt >= ctx.getup_hold_sec && ws.fall_direction == 0) {
      ctx.getup_executing = false;
      ctx.getup_triggered = false;
      ctx.request_transition("ready");
    }
  }
};

}  // namespace

class FSMNode : public rclcpp::Node, public TaskPerformer
{
public:
  FSMNode()
  : Node("fsm_node"),
    ctx_(this),
    fsm_(ctx_)
  {
    declare_and_load_params();

    state_sub_ = this->create_subscription<maxwell_msgs::msg::WorldState>(
      "/world/state",
      rclcpp::QoS(10),
      std::bind(&FSMNode::state_callback, this, std::placeholders::_1));

    walk_pub_ = this->create_publisher<maxwell_msgs::msg::WalkCmd>("/walk/cmd", rclcpp::QoS(10));
    action_pub_ = this->create_publisher<maxwell_msgs::msg::ActionCmd>("/action/cmd", rclcpp::QoS(10));
    scan_pub_ = this->create_publisher<maxwell_msgs::msg::ScanCmd>("/scan/cmd", rclcpp::QoS(10));

    register_states();
    fsm_.set_initial_state("ready");

    timer_ = this->create_wall_timer(
      100ms,
      std::bind(&FSMNode::tick, this));

    RCLCPP_INFO(this->get_logger(), "fsm_node original-style framework version started");
  }

private:
  void declare_and_load_params()
  {
    ctx_.ball_lost_tolerance =
      this->declare_parameter<int>("ball_lost_tolerance", 3);

    ctx_.search_to_goto_dir_threshold_deg =
      this->declare_parameter<double>("search_to_goto_dir_threshold_deg", 60.0);

    ctx_.goto_turn_only_dir_threshold_deg =
      this->declare_parameter<double>("goto_turn_only_dir_threshold_deg", 20.0);

    ctx_.goto_walk_turn_dir_threshold_deg =
      this->declare_parameter<double>("goto_walk_turn_dir_threshold_deg", 5.0);

    ctx_.goto_to_align_distance_threshold =
      this->declare_parameter<double>("goto_to_align_distance_threshold", 0.35);

    ctx_.align_forward_min =
      this->declare_parameter<double>("align_forward_min", 0.14);

    ctx_.align_forward_max =
      this->declare_parameter<double>("align_forward_max", 0.20);

    ctx_.align_lateral_abs_max =
      this->declare_parameter<double>("align_lateral_abs_max", 0.03);

    ctx_.align_dir_abs_max_deg =
      this->declare_parameter<double>("align_dir_abs_max_deg", 10.0);

    ctx_.kick_hold_sec =
      this->declare_parameter<double>("kick_hold_sec", 1.2);

    ctx_.getup_hold_sec =
      this->declare_parameter<double>("getup_hold_sec", 1.2);

    ctx_.require_goal_alignment =
      this->declare_parameter<bool>("require_goal_alignment", false);

    ctx_.prefer_dribble_when_goal_not_visible =
      this->declare_parameter<bool>("prefer_dribble_when_goal_not_visible", false);

    ctx_.max_turn_deg =
      this->declare_parameter<double>("max_turn_deg", 15.0);
  }

  void register_states()
  {
    fsm_.add_state(std::make_shared<ReadyState>());
    fsm_.add_state(std::make_shared<SearchBallState>());
    fsm_.add_state(std::make_shared<GotoBallState>());
    fsm_.add_state(std::make_shared<AlignBallState>());
    fsm_.add_state(std::make_shared<AlignGoalState>());
    fsm_.add_state(std::make_shared<KickBallState>());
    fsm_.add_state(std::make_shared<DribbleState>());
    fsm_.add_state(std::make_shared<SLState>());
    fsm_.add_state(std::make_shared<GetUpState>());
  }

  void state_callback(const maxwell_msgs::msg::WorldState::SharedPtr msg)
  {
    ctx_.set_world_state(*msg);
    ctx_.have_state = true;
    ctx_.last_state_time = this->now();

    if (msg->ball_seen) {
      ctx_.ball_lost_count = 0;
    } else {
      ctx_.ball_lost_count++;
    }

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "world_state recv: state=%s valid=%d fall=%d ball_seen=%d dist=%.2f dir=%.1f lost=%d",
      fsm_.current_state_name().c_str(),
      msg->valid,
      msg->fall_direction,
      msg->ball_seen,
      msg->ball_distance,
      msg->ball_dir_deg,
      ctx_.ball_lost_count);
  }

  void tick()
  {
    if (!ctx_.have_state) {
      publish_walk(0.0f, 0.0f, 0.0f, false);
      publish_scan(kScanInitYaw, kScanInitPitch, maxwell_msgs::msg::ScanCmd::HEAD_STATE_LOOKAT);
      return;
    }

    const double dt = (this->now() - ctx_.last_state_time).seconds();
    if (dt > 0.5) {
      publish_walk(0.0f, 0.0f, 0.0f, false);
      publish_scan(kScanInitYaw, kScanInitPitch, maxwell_msgs::msg::ScanCmd::HEAD_STATE_LOOKAT);
      RCLCPP_WARN_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        2000,
        "/world/state timeout");
      return;
    }

    if (!ctx_.ws().valid) {
      publish_walk(0.0f, 0.0f, 0.0f, false);
      publish_scan(kScanInitYaw, kScanInitPitch, maxwell_msgs::msg::ScanCmd::HEAD_STATE_LOOKAT);
      return;
    }

    TaskList tasks = fsm_.tick();
    perform(tasks);
  }

  void perform(TaskList & tasks)
  {
    for (auto & task : tasks) {
      task->perform(*this);
    }
  }

public:
  // ===== TaskPerformer 接口 =====
  void publish_walk(float x, float y, float dir, bool enable) override
  {
    maxwell_msgs::msg::WalkCmd msg;
    msg.x = x;
    msg.y = y;
    msg.dir = dir;
    msg.enable = enable;
    walk_pub_->publish(msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "publish walk: enable=%d x=%.3f y=%.3f dir=%.3f",
      enable, x, y, dir);
  }

  void publish_action(const std::string & action_name, bool trigger = true) override
  {
    maxwell_msgs::msg::ActionCmd msg;
    msg.action_name = action_name;
    msg.trigger = trigger;
    action_pub_->publish(msg);

    RCLCPP_INFO(
      this->get_logger(),
      "publish action: %s trigger=%d",
      action_name.c_str(),
      trigger);
  }

  void publish_scan(float yaw, float pitch, uint8_t state) override
  {
    maxwell_msgs::msg::ScanCmd msg;
    msg.yaw = yaw;
    msg.pitch = pitch;
    msg.state = state;
    scan_pub_->publish(msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "publish scan: yaw=%.2f pitch=%.2f state=%u",
      yaw, pitch, static_cast<unsigned int>(state));
  }

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<maxwell_msgs::msg::WorldState>::SharedPtr state_sub_;
  rclcpp::Publisher<maxwell_msgs::msg::WalkCmd>::SharedPtr walk_pub_;
  rclcpp::Publisher<maxwell_msgs::msg::ActionCmd>::SharedPtr action_pub_;
  rclcpp::Publisher<maxwell_msgs::msg::ScanCmd>::SharedPtr scan_pub_;

  FSMContext ctx_;
  FSM fsm_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FSMNode>());
  rclcpp::shutdown();
  return 0;
}
