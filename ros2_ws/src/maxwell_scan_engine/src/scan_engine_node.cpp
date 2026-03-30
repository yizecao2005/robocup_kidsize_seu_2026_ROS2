#include "maxwell_scan_engine/scan_engine_node.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

using std::placeholders::_1;

namespace maxwell_scan_engine
{

namespace
{
constexpr float kHeadPitchMinAngle = 0.0f;
constexpr float kHeadPitchMidAngle = 30.0f;
constexpr float kHeadPitchMaxAngle = 60.0f;
constexpr double kDegToRad = 0.017453292519943295;

// 旧版 post_search_table 结构保持一致：[pitch, yaw]
constexpr float kPostSearchTable[][2] = {
  {kHeadPitchMinAngle, 90.0f},
  {kHeadPitchMinAngle, -90.0f},
  {kHeadPitchMidAngle, -90.0f},
  {kHeadPitchMidAngle, 90.0f},
};
}  // namespace

ScanEngineNode::ScanEngineNode()
: Node("scan_engine_node")
{
  // === 迁移修改点 ===
  // 1) 旧版 CONF 配置改为 ROS2 参数
  // 2) 原线程循环 run() 改为 ROS2 timer 驱动
  const double pitch_min = declare_parameter<double>("scan.pitch.min", 0.0);
  const double pitch_max = declare_parameter<double>("scan.pitch.max", 60.0);
  const double yaw_min = declare_parameter<double>("scan.yaw.min", -90.0);
  const double yaw_max = declare_parameter<double>("scan.yaw.max", 90.0);
  const double init_yaw = declare_parameter<double>("scan.init.yaw", 0.0);
  const double init_pitch = declare_parameter<double>("scan.init.pitch", 30.0);
  yaw_joint_name_ = declare_parameter<std::string>("scan.yaw_joint_name", "jhead1");
  pitch_joint_name_ = declare_parameter<std::string>("scan.pitch_joint_name", "jhead2");
  joint_state_in_degrees_ = declare_parameter<bool>("scan.joint_state_in_degrees", false);
  pitch_range_ = {static_cast<float>(pitch_min), static_cast<float>(pitch_max)};
  yaw_range_ = {static_cast<float>(yaw_min), static_cast<float>(yaw_max)};
  head_init_deg_ = {static_cast<float>(init_yaw), static_cast<float>(init_pitch)};

  head_state_ = HEAD_STATE_LOOKAT;
  yaw_ = head_init_deg_[0];
  pitch_ = head_init_deg_[1];

  // 原 head_pitch_table 取值参考：60 30 0
  // SEARCH_BALL 扫描表（手动简化为 5 点）
  // pitch 45: yaw: 20, -20
  // pitch 0: yaw: -40, 0, 40
  // pitch 60: yaw: 50, 0, -50
  // pitch 30: yaw: -70, -23.33, 23.33, 70
  // pitch 0: yaw: 90, 45, 0, -45, -90 
  // 说明：scan_engine_node 会按 ball_search_table_ 下发 yaw/pitch。
  ball_search_table_.push_back({45.0f, 20.0f});
  ball_search_table_.push_back({45.0f, -20.0f});
  ball_search_table_.push_back({0.0f, -40.0f});
  ball_search_table_.push_back({0.0f, 0.0f});
  ball_search_table_.push_back({0.0f, 40.0f});

  // SEARCH_POST 扫描表（与 SEARCH_BALL 一样：离散表驱动遍历）
  // 说明：原实现使用 pitch=60/30 并按 step=0.8deg 逐步扫过 yaw；这里改为固定 5 点离散遍历。
  // 点序（对应原阶段的粗采样）：pitch60（+90 -> 0 -> -90），然后 pitch30（-90 -> +90）
  post_search_table_.push_back({45.0f, 20.0f});
  post_search_table_.push_back({45.0f, -20.0f});
  post_search_table_.push_back({0.0f, -40.0f});
  post_search_table_.push_back({0.0f, 0.0f});
  post_search_table_.push_back({0.0f, 40.0f});

  scan_sub_ = create_subscription<maxwell_msgs::msg::ScanCmd>(
    "/scan/cmd", rclcpp::QoS(10), std::bind(&ScanEngineNode::on_scan_cmd, this, _1));
  joint_cmd_pub_ = create_publisher<sensor_msgs::msg::JointState>("/scan/joint_commands", rclcpp::QoS(10));

  timer_ = create_wall_timer(std::chrono::milliseconds(100), std::bind(&ScanEngineNode::run, this));

  RCLCPP_INFO(
    get_logger(),
    "scan_engine_node started, sub=/scan/cmd pub=/scan/joint_commands init(yaw=%.2f, pitch=%.2f)",
    yaw_, pitch_);
}

void ScanEngineNode::set_params(float yaw, float pitch, Head_State state)
{
  std::lock_guard<std::mutex> lock(param_mtx_);
  yaw_ = yaw;
  pitch_ = pitch;
  head_state_ = state;
}

void ScanEngineNode::on_scan_cmd(const maxwell_msgs::msg::ScanCmd::SharedPtr msg)
{
  // === 迁移修改点 ===
  // ScanCmd 已从 mode 字符串迁移到 yaw/pitch/state 数值结构，直接映射旧版 LookTask 语义。
  Head_State state = HEAD_STATE_LOOKAT;
  switch (msg->state) {
    case maxwell_msgs::msg   ::ScanCmd::HEAD_STATE_LOOKAT:
      state = HEAD_STATE_LOOKAT;
      break;
    case maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_BALL:
      state = HEAD_STATE_SEARCH_BALL;
      search_ball_end_ = false;
      break;
    case maxwell_msgs::msg::ScanCmd::HEAD_STATE_SEARCH_POST:
      state = HEAD_STATE_SEARCH_POST;
      search_post_end_ = false;
      break;
    case maxwell_msgs::msg::ScanCmd::HEAD_STATE_TRACK_BALL:
      state = HEAD_STATE_TRACK_BALL;
      break;
    default:
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "invalid scan state: %u",
        static_cast<unsigned int>(msg->state));
      state = HEAD_STATE_LOOKAT;
      break;
  }
  set_params(msg->yaw, msg->pitch, state);
}

void ScanEngineNode::run()
{
  if (!is_alive_) {
    return;
  }

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000, "state: %d", head_state_.load());

  const Head_State current_state = static_cast<Head_State>(head_state_.load());
  if (current_state != last_head_state_) {
    // 进入/退出扫描模式时，重置“每点停留计数器”
    if (current_state == HEAD_STATE_SEARCH_BALL) {
      ball_search_index_ = 0;
      ball_search_tick_counter_ = 0;
      // 也重置 yaw/pitch 到表首点，避免上次停止在中间位置
      if (!ball_search_table_.empty()) {
        pitch_ = ball_search_table_[0][0];
        yaw_ = ball_search_table_[0][1];
      }
    } else if (current_state == HEAD_STATE_SEARCH_POST) {
      post_search_index_ = 0;
      post_search_tick_counter_ = 0;
      // 也重置 yaw/pitch 到表首点，避免上次停止在中间位置
      if (!post_search_table_.empty()) {
        pitch_ = post_search_table_[0][0];
        yaw_ = post_search_table_[0][1];
      }
    } else {
      ball_search_tick_counter_ = 0;
      post_search_tick_counter_ = 0;
    }
    last_head_state_ = current_state;
  }

  if (current_state == HEAD_STATE_SEARCH_BALL) {

    const auto & deg = ball_search_table_[ball_search_index_];
    {
      std::lock_guard<std::mutex> lock(param_mtx_);
      pitch_ = deg[0];
      yaw_ = deg[1];
    } 

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "SEARCH_BALL: yaw=%.2f pitch=%.2f", yaw_, pitch_);

    // 每点停留 1s：timer=100ms => 10 次 run() 才切换到下一个点
    ++ball_search_tick_counter_;
    constexpr std::size_t kBallSearchTicksPerPoint = 10;
    if (ball_search_tick_counter_ >= kBallSearchTicksPerPoint) {
      ball_search_tick_counter_ = 0;
      ball_search_index_ = (ball_search_index_ + 1) % ball_search_table_.size();
    }
  } else if (current_state == HEAD_STATE_SEARCH_POST) {

    const auto & deg = post_search_table_[post_search_index_];
    {
      std::lock_guard<std::mutex> lock(param_mtx_);
      pitch_ = deg[0];
      yaw_ = deg[1];
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "SEARCH_POST: yaw=%.2f pitch=%.2f", yaw_, pitch_);

    // 每点停留 1s：timer=100ms => 10 次 run() 才切换到下一个点
    ++post_search_tick_counter_;
    constexpr std::size_t kPostSearchTicksPerPoint = 10;
    if (post_search_tick_counter_ >= kPostSearchTicksPerPoint) {
      post_search_tick_counter_ = 0;
      post_search_index_ = (post_search_index_ + 1) % post_search_table_.size();
    }
  } else {
    // LOOKAT/TRACK_BALL 基础迁移版本先只保留目标角输出。
    float yaw = 0.0f;
    float pitch = 0.0f;
    {
      std::lock_guard<std::mutex> lock(param_mtx_);
      yaw = yaw_;
      pitch = pitch_;
    }
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *get_clock(), 1000, "LOOKAT/TRACK: yaw=%.2f pitch=%.2f", yaw, pitch);
  }

  // 迁移说明：old_src 中由 add_head_degs() 下发头部角度，这里改为 ROS2 JointState 话题发布。
  float yaw = 0.0f;
  float pitch = 0.0f;
  {
    std::lock_guard<std::mutex> lock(param_mtx_);
    yaw = yaw_;
    pitch = pitch_;
  }
  publish_head_joint_commands(yaw, pitch);
}

void ScanEngineNode::publish_head_joint_commands(float yaw_deg, float pitch_deg)
{
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = now();
  msg.name = {yaw_joint_name_, pitch_joint_name_};

  if (joint_state_in_degrees_) {
    msg.position = {static_cast<double>(yaw_deg), static_cast<double>(pitch_deg)};
  } else {
    msg.position = {
      static_cast<double>(yaw_deg) * kDegToRad,
      static_cast<double>(pitch_deg) * kDegToRad
    };
  }

  joint_cmd_pub_->publish(msg);
}

}  // namespace maxwell_scan_engine

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<maxwell_scan_engine::ScanEngineNode>());
  rclcpp::shutdown();
  return 0;
}
