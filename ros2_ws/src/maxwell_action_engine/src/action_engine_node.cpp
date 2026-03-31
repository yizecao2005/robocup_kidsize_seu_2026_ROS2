#include "maxwell_action_engine/action_engine_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>

using std::placeholders::_1;

namespace maxwell_action_engine
{

ActionEngineNode::ActionEngineNode(const rclcpp::NodeOptions & options)
: Node("action_engine_node", options)
{
  // ==================== parameters ====================
  this->declare_parameter<double>("control_rate", 100.0);
  control_rate_ = this->get_parameter("control_rate").as_double();

  std::string pkg_share = ament_index_cpp::get_package_share_directory("maxwell_common");
  std::string robot_file = this->declare_parameter<std::string>(
    "robot_file", pkg_share + "/data/model/robot.conf");
  std::string action_file = this->declare_parameter<std::string>(
    "action_file", pkg_share + "/data/action/acts1.conf");
  std::string offset_file = this->declare_parameter<std::string>(
    "offset_file", pkg_share + "/data/action/offset1.conf");

  // ==================== initialize Robot model ====================
  RCLCPP_INFO(this->get_logger(), "Loading robot model: %s", robot_file.c_str());
  RCLCPP_INFO(this->get_logger(), "Loading action file: %s", action_file.c_str());
  robot::ROBOT->init(robot_file, action_file, offset_file);
  RCLCPP_INFO(this->get_logger(), "Robot model initialized, acts: %zu, poses: %zu",
    robot::ROBOT->get_act_map().size(), robot::ROBOT->get_pos_map().size());

  // Initialize current_degs_ to zero for all body joints
  for (const auto & name : body_joint_names_) {
    current_degs_[name] = 0.0;
  }

  // ==================== subscribers ====================
  action_cmd_sub_ = this->create_subscription<maxwell_msgs::msg::ActionCmd>(
    "/action/cmd", 10, std::bind(&ActionEngineNode::on_action_cmd, this, _1));

  joint_states_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, std::bind(&ActionEngineNode::on_joint_states, this, _1));

  // ==================== publishers ====================
  joint_cmd_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "/action/joint_commands", 10);

  action_finished_pub_ = this->create_publisher<std_msgs::msg::Bool>(
    "/action/finished", 10);

  // ==================== timer ====================
  auto period = std::chrono::duration<double>(1.0 / control_rate_);
  publish_timer_ = this->create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&ActionEngineNode::on_publish_timer, this));

  RCLCPP_INFO(this->get_logger(),
    "ActionEngineNode started, control_rate=%.1f Hz", control_rate_);
}

// ==================== callbacks ====================

void ActionEngineNode::on_action_cmd(const maxwell_msgs::msg::ActionCmd::SharedPtr msg)
{
  if (!msg->trigger) {
    RCLCPP_INFO(this->get_logger(), "Received action cancel: %s", msg->action_name.c_str());
    std::lock_guard<std::mutex> lock(trajectory_mutex_);
    trajectory_queue_.clear();
    in_action_ = false;
    return;
  }

  if (in_action_) {
    RCLCPP_WARN(this->get_logger(),
      "Action already running, ignoring new request: %s", msg->action_name.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Received action command: %s", msg->action_name.c_str());

  if (prepare_trajectory(msg->action_name)) { // 此处进行插值和IK，生成的结果放在trajectory_queue_，等待被发送
    in_action_ = true;
    RCLCPP_INFO(this->get_logger(), "Trajectory prepared, %zu frames",
      trajectory_queue_.size());
  } else {
    RCLCPP_ERROR(this->get_logger(), "Failed to prepare trajectory for: %s",
      msg->action_name.c_str());
  }
}

void ActionEngineNode::on_joint_states(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (in_action_) {
    return;
  }

  std::lock_guard<std::mutex> lock(current_degs_mutex_);
  for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    auto it = current_degs_.find(msg->name[i]);
    if (it != current_degs_.end()) {
      it->second = msg->position[i];
    }
  }
}

void ActionEngineNode::on_publish_timer()
{
  std::lock_guard<std::mutex> lock(trajectory_mutex_);

  if (trajectory_queue_.empty()) {
    if (in_action_) {
      in_action_ = false;
      auto msg = std_msgs::msg::Bool();
      msg.data = true;
      action_finished_pub_->publish(msg);
      RCLCPP_INFO(this->get_logger(), "Action finished");
    }
    return;
  }

  auto & frame = trajectory_queue_.front();
  joint_cmd_pub_->publish(make_joint_state(frame));

  {
    std::lock_guard<std::mutex> deg_lock(current_degs_mutex_);
    current_degs_ = frame;
  }

  trajectory_queue_.pop_front(); //每次发送队头的一组关节信息，并且将其删除
}

// ==================== action execution ====================

bool ActionEngineNode::prepare_trajectory(const std::string & action_name)
{
  const auto & act_map = robot::ROBOT->get_act_map();
  auto aiter = act_map.find(action_name);
  if (aiter == act_map.end()) {
    RCLCPP_WARN(this->get_logger(), "Cannot find action: %s", action_name.c_str());
    return false;
  }

  // Decompose action into keyframe poses and times (migrated from ActionTask::perform)
  const auto & act = aiter->second;
  std::vector<std::map<robot::robot_motion, robot::robot_pose>> poses;
  std::vector<int> pos_times;

  for (const auto & one_pos : act.poses) {
    auto pit = robot::ROBOT->get_pos_map().find(one_pos.pos_name);
    if (pit == robot::ROBOT->get_pos_map().end()) {
      RCLCPP_WARN(this->get_logger(), "Cannot find pose: %s", one_pos.pos_name.c_str());
      return false;
    }
    pos_times.push_back(one_pos.act_time);
    poses.push_back(pit->second.pose_info);  // 解析出每个分解动作的六个末梢位姿及时间
  }

  if (poses.empty()) {
    RCLCPP_WARN(this->get_logger(), "Action '%s' has no poses", action_name.c_str());
    return false;
  }

  // Pre-compute trajectory (migrated from ActionEngine::run)
  std::lock_guard<std::mutex> lock(trajectory_mutex_);
  trajectory_queue_.clear();

  // ---- Phase 1: transition from current position to first keyframe ----
  std::map<std::string, double> first_ik;
  if (!compute_ik(poses[0], first_ik)) { // 先对第一个分解动作求IK
    RCLCPP_ERROR(this->get_logger(), "IK failed for first keyframe");
    return false;
  }

  int act_time = pos_times[0];

  // Check if already at target (migrated from old "odc" skip logic)
  bool already_at_target = true;
  {
    std::lock_guard<std::mutex> deg_lock(current_degs_mutex_);
    for (const auto & jd : first_ik) {
      auto it = current_degs_.find(jd.first);
      if (it == current_degs_.end() || std::fabs(it->second - jd.second) > 1e-4) {
        already_at_target = false;
        break;
      }
    }

    if (!already_at_target) {
      interpolate_joints(current_degs_, first_ik, act_time); // 对“当前动作”to“第一个分解动作”进行关节级插值
    }
  }

  // ---- Phase 2+: interpolate between consecutive keyframes ----
  if (poses.size() >= 2) {
    for (size_t i = 1; i < poses.size(); i++) {
      auto pos1 = poses[i - 1];
      auto pos2 = poses[i];
      auto act_poses = interpolate_poses(pos1, pos2, pos_times[i]); //位姿级插值，结果在act_poses中

      if (i == poses.size() - 1) {
        act_poses.push_back(pos2);
      }

      for (const auto & act_pos : act_poses) {
        std::map<std::string, double> ik_result;
        if (compute_ik(act_pos, ik_result)) { // 对每个插值后的动作点求IK
          trajectory_queue_.push_back(ik_result); // 将IK结果存储到trajectory_queue_中
        } else {
          RCLCPP_WARN(this->get_logger(), "IK error during trajectory generation");
        }
      }
    }
  }

  return !trajectory_queue_.empty();
}

std::vector<std::map<robot::robot_motion, robot::robot_pose>>
ActionEngineNode::interpolate_poses(
  std::map<robot::robot_motion, robot::robot_pose> & pos1,
  std::map<robot::robot_motion, robot::robot_pose> & pos2,
  int act_time)
{
  // Migrated from ActionEngine::get_poses() -- linear interpolation in Cartesian/Euler space
  Eigen::Vector3d poseb1(pos1[robot::MOTION_BODY].x, pos1[robot::MOTION_BODY].y, pos1[robot::MOTION_BODY].z);
  Eigen::Vector3d poseb2(pos2[robot::MOTION_BODY].x, pos2[robot::MOTION_BODY].y, pos2[robot::MOTION_BODY].z);
  Eigen::Vector3d posel1(pos1[robot::MOTION_LEFT_FOOT].x, pos1[robot::MOTION_LEFT_FOOT].y, pos1[robot::MOTION_LEFT_FOOT].z);
  Eigen::Vector3d posel2(pos2[robot::MOTION_LEFT_FOOT].x, pos2[robot::MOTION_LEFT_FOOT].y, pos2[robot::MOTION_LEFT_FOOT].z);
  Eigen::Vector3d poser1(pos1[robot::MOTION_RIGHT_FOOT].x, pos1[robot::MOTION_RIGHT_FOOT].y, pos1[robot::MOTION_RIGHT_FOOT].z);
  Eigen::Vector3d poser2(pos2[robot::MOTION_RIGHT_FOOT].x, pos2[robot::MOTION_RIGHT_FOOT].y, pos2[robot::MOTION_RIGHT_FOOT].z);

  Eigen::Vector3d pposeb1(pos1[robot::MOTION_BODY].pitch, pos1[robot::MOTION_BODY].roll, pos1[robot::MOTION_BODY].yaw);
  Eigen::Vector3d pposeb2(pos2[robot::MOTION_BODY].pitch, pos2[robot::MOTION_BODY].roll, pos2[robot::MOTION_BODY].yaw);
  Eigen::Vector3d pposel1(pos1[robot::MOTION_LEFT_FOOT].pitch, pos1[robot::MOTION_LEFT_FOOT].roll, pos1[robot::MOTION_LEFT_FOOT].yaw);
  Eigen::Vector3d pposel2(pos2[robot::MOTION_LEFT_FOOT].pitch, pos2[robot::MOTION_LEFT_FOOT].roll, pos2[robot::MOTION_LEFT_FOOT].yaw);
  Eigen::Vector3d pposer1(pos1[robot::MOTION_RIGHT_FOOT].pitch, pos1[robot::MOTION_RIGHT_FOOT].roll, pos1[robot::MOTION_RIGHT_FOOT].yaw);
  Eigen::Vector3d pposer2(pos2[robot::MOTION_RIGHT_FOOT].pitch, pos2[robot::MOTION_RIGHT_FOOT].roll, pos2[robot::MOTION_RIGHT_FOOT].yaw);

  Eigen::Vector3d poselh1(pos1[robot::MOTION_LEFT_HAND].x, pos1[robot::MOTION_LEFT_HAND].y, pos1[robot::MOTION_LEFT_HAND].z);
  Eigen::Vector3d poselh2(pos2[robot::MOTION_LEFT_HAND].x, pos2[robot::MOTION_LEFT_HAND].y, pos2[robot::MOTION_LEFT_HAND].z);
  Eigen::Vector3d poserh1(pos1[robot::MOTION_RIGHT_HAND].x, pos1[robot::MOTION_RIGHT_HAND].y, pos1[robot::MOTION_RIGHT_HAND].z);
  Eigen::Vector3d poserh2(pos2[robot::MOTION_RIGHT_HAND].x, pos2[robot::MOTION_RIGHT_HAND].y, pos2[robot::MOTION_RIGHT_HAND].z);

  Eigen::Vector3d dposeb = poseb2 - poseb1;
  Eigen::Vector3d dposel = posel2 - posel1;
  Eigen::Vector3d dposer = poser2 - poser1;
  Eigen::Vector3d dposelh = poselh2 - poselh1;
  Eigen::Vector3d dposerh = poserh2 - poserh1;

  Eigen::Vector3d dpposeb = pposeb2 - pposeb1;
  Eigen::Vector3d dpposel = pposel2 - pposel1;
  Eigen::Vector3d dpposer = pposer2 - pposer1;

  int count = act_time;
  double dbx = dposeb.x() / count, dby = dposeb.y() / count, dbz = dposeb.z() / count;
  double dbpi = dpposeb.x() / count, dbro = dpposeb.y() / count, dbya = dpposeb.z() / count;
  double dlx = dposel.x() / count, dly = dposel.y() / count, dlz = dposel.z() / count;
  double dlpi = dpposel.x() / count, dlro = dpposel.y() / count, dlya = dpposel.z() / count;
  double drx = dposer.x() / count, dry = dposer.y() / count, drz = dposer.z() / count;
  double drpi = dpposer.x() / count, drro = dpposer.y() / count, drya = dpposer.z() / count;
  double dlhx = dposelh.x() / count, dlhz = dposelh.z() / count;
  double drhx = dposerh.x() / count, drhz = dposerh.z() / count;

  std::vector<std::map<robot::robot_motion, robot::robot_pose>> act_poses;
  for (int i = 0; i < count; i++) {
    std::map<robot::robot_motion, robot::robot_pose> temp_pose_map;
    robot::robot_pose temp_pose{};

    temp_pose.x = static_cast<float>(poselh1.x() + i * dlhx);
    temp_pose.z = static_cast<float>(poselh1.z() + i * dlhz);
    temp_pose_map[robot::MOTION_LEFT_HAND] = temp_pose;

    temp_pose = {};
    temp_pose.x = static_cast<float>(poserh1.x() + i * drhx);
    temp_pose.z = static_cast<float>(poserh1.z() + i * drhz);
    temp_pose_map[robot::MOTION_RIGHT_HAND] = temp_pose;

    temp_pose = {};
    temp_pose.x = static_cast<float>(poseb1.x() + i * dbx);
    temp_pose.y = static_cast<float>(poseb1.y() + i * dby);
    temp_pose.z = static_cast<float>(poseb1.z() + i * dbz);
    temp_pose.pitch = static_cast<float>(pposeb1.x() + i * dbpi);
    temp_pose.roll = static_cast<float>(pposeb1.y() + i * dbro);
    temp_pose.yaw = static_cast<float>(pposeb1.z() + i * dbya);
    temp_pose_map[robot::MOTION_BODY] = temp_pose;

    temp_pose = {};
    temp_pose.x = static_cast<float>(posel1.x() + i * dlx);
    temp_pose.y = static_cast<float>(posel1.y() + i * dly);
    temp_pose.z = static_cast<float>(posel1.z() + i * dlz);
    temp_pose.pitch = static_cast<float>(pposel1.x() + i * dlpi);
    temp_pose.roll = static_cast<float>(pposel1.y() + i * dlro);
    temp_pose.yaw = static_cast<float>(pposel1.z() + i * dlya);
    temp_pose_map[robot::MOTION_LEFT_FOOT] = temp_pose;

    temp_pose = {};
    temp_pose.x = static_cast<float>(poser1.x() + i * drx);
    temp_pose.y = static_cast<float>(poser1.y() + i * dry);
    temp_pose.z = static_cast<float>(poser1.z() + i * drz);
    temp_pose.pitch = static_cast<float>(pposer1.x() + i * drpi);
    temp_pose.roll = static_cast<float>(pposer1.y() + i * drro);
    temp_pose.yaw = static_cast<float>(pposer1.z() + i * drya);
    temp_pose_map[robot::MOTION_RIGHT_FOOT] = temp_pose;

    act_poses.push_back(temp_pose_map);
  }
  return act_poses;
}

bool ActionEngineNode::compute_ik(
  const std::map<robot::robot_motion, robot::robot_pose> & pose,
  std::map<std::string, double> & joint_degs)
{
  joint_degs.clear();

  auto body_it = pose.find(robot::MOTION_BODY);
  auto lfoot_it = pose.find(robot::MOTION_LEFT_FOOT);
  auto rfoot_it = pose.find(robot::MOTION_RIGHT_FOOT);
  auto lhand_it = pose.find(robot::MOTION_LEFT_HAND);
  auto rhand_it = pose.find(robot::MOTION_RIGHT_HAND);

  if (body_it == pose.end() || lfoot_it == pose.end() || rfoot_it == pose.end() ||
    lhand_it == pose.end() || rhand_it == pose.end())
  {
    RCLCPP_ERROR(this->get_logger(), "Pose missing required motion components");
    return false;
  }

  robot_math::TransformMatrix body_mat = robot::ROBOT->get_body_mat_from_pose(body_it->second);
  robot_math::TransformMatrix leftfoot_mat =
    robot::ROBOT->get_foot_mat_from_pose(lfoot_it->second, true);
  robot_math::TransformMatrix rightfoot_mat =
    robot::ROBOT->get_foot_mat_from_pose(rfoot_it->second, false);

  Eigen::Vector3d lefthand, righthand;
  lefthand[0] = lhand_it->second.x;
  lefthand[1] = 0.0;
  lefthand[2] = lhand_it->second.z;
  righthand[0] = rhand_it->second.x;
  righthand[1] = 0.0;
  righthand[2] = rhand_it->second.z;

  std::vector<double> degs;

  // Left leg IK (output is radians)
  if (!robot::ROBOT->leg_inverse_kinematics(body_mat, leftfoot_mat, degs, true)) {
    RCLCPP_ERROR(this->get_logger(), "Left leg IK failed");
    return false;
  }
  joint_degs["jlhip3"] = degs[0];
  joint_degs["jlhip2"] = degs[1];
  joint_degs["jlhip1"] = degs[2];
  joint_degs["jlknee"] = degs[3];
  joint_degs["jlankle2"] = degs[4];
  joint_degs["jlankle1"] = degs[5];

  // Right leg IK
  if (!robot::ROBOT->leg_inverse_kinematics(body_mat, rightfoot_mat, degs, false)) {
    RCLCPP_ERROR(this->get_logger(), "Right leg IK failed");
    return false;
  }
  joint_degs["jrhip3"] = degs[0];
  joint_degs["jrhip2"] = degs[1];
  joint_degs["jrhip1"] = degs[2];
  joint_degs["jrknee"] = degs[3];
  joint_degs["jrankle2"] = degs[4];
  joint_degs["jrankle1"] = degs[5];

  // Left arm IK
  if (!robot::ROBOT->arm_inverse_kinematics(lefthand, degs)) {
    RCLCPP_ERROR(this->get_logger(), "Left arm IK failed");
    return false;
  }
  joint_degs["jlshoulder1"] = degs[0];
  joint_degs["jlelbow"] = -degs[2];

  // Right arm IK
  if (!robot::ROBOT->arm_inverse_kinematics(righthand, degs)) {
    RCLCPP_ERROR(this->get_logger(), "Right arm IK failed");
    return false;
  }
  joint_degs["jrshoulder1"] = degs[0];
  joint_degs["jrelbow"] = degs[2];

  return true;
}

void ActionEngineNode::interpolate_joints(
  const std::map<std::string, double> & from,
  const std::map<std::string, double> & to,
  int steps)
{
  if (steps <= 0) {
    steps = 1;
  }

  std::map<std::string, double> diff;
  for (const auto & jd : to) {
    auto it = from.find(jd.first);
    double from_val = (it != from.end()) ? it->second : 0.0;
    diff[jd.first] = jd.second - from_val;
  }

  for (int i = 1; i <= steps; i++) {
    std::map<std::string, double> frame;
    for (const auto & jd : diff) {
      auto it = from.find(jd.first);
      double from_val = (it != from.end()) ? it->second : 0.0;
      frame[jd.first] = from_val + i * jd.second / static_cast<double>(steps);
    }
    trajectory_queue_.push_back(frame);
  }
}

sensor_msgs::msg::JointState ActionEngineNode::make_joint_state(
  const std::map<std::string, double> & joint_degs)
{
  sensor_msgs::msg::JointState msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "base_link";

  for (const auto & name : body_joint_names_) {
    auto it = joint_degs.find(name);
    if (it != joint_degs.end()) {
      msg.name.push_back(name);
      msg.position.push_back(it->second);
    }
  }

  return msg;
}

}  // namespace maxwell_action_engine
