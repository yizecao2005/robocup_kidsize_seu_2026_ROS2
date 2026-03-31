/**
 * @file adapter_node.cpp
 * @brief MADT ROS2节点实现
 */

#include "adapter/adapter_node.hpp"
#include <chrono>

using namespace std::chrono_literals;

namespace adapter
{

AdapterNode::AdapterNode(const rclcpp::NodeOptions &options)
    : Node("adapter_node", options)
{
    // ==================== 声明并获取参数 ====================
    this->declare_parameter<double>("control_rate", 100.0);
    this->declare_parameter<int>("action_timeout_ms", 5000);
    
    control_rate_ = this->get_parameter("control_rate").as_double();
    action_timeout_ms_ = this->get_parameter("action_timeout_ms").as_int();
    
    // 头部关节列表
    head_joints_ = {"jhead1", "jhead2"};
    
    // 身体关节列表（18个自由度减去头部）
    body_joints_ = {
        // 右臂
        "jrshoulder1", "jrelbow",
        // 左臂
        "jlshoulder1", "jlelbow",
        // 右腿
        "jrhip3", "jrhip2", "jrhip1", "jrknee", "jrankle2", "jrankle1",
        // 左腿
        "jlhip3", "jlhip2", "jlhip1", "jlknee", "jlankle2", "jlankle1"
    };

    // 初始化关节角度缓存为 0，确保节点启动后可输出完整零位姿
    for (const auto & joint_name : head_joints_) {
        scan_degs_[joint_name] = 0.0;
    }
    for (const auto & joint_name : body_joints_) {
        walk_degs_[joint_name] = 0.0;
        action_degs_[joint_name] = 0.0;
    }

    // ==================== 创建订阅者 ====================
    
    // WalkEngine指令（身体关节）
    walk_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "walk/joint_commands", 10,
        std::bind(&AdapterNode::onWalkCommand, this, std::placeholders::_1));
    
    // ActionEngine指令（身体关节，优先级高）
    action_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "action/joint_commands", 10,
        std::bind(&AdapterNode::onActionCommand, this, std::placeholders::_1));
    
    // ScanEngine指令（头部关节）
    scan_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "scan/joint_commands", 10,
        std::bind(&AdapterNode::onScanCommand, this, std::placeholders::_1));
    
    // Action完成信号
    action_finished_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "action/finished", 10,
        std::bind(&AdapterNode::onActionFinished, this, std::placeholders::_1));

    // ==================== 创建发布者 ====================
    
    // 发布给Motor的合并指令
    joint_cmd_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "joint_commands", 10);
    
    // 状态发布（调试用）
    action_running_pub_ = this->create_publisher<std_msgs::msg::Bool>(
        "adapter/action_running", 10);
    status_pub_ = this->create_publisher<std_msgs::msg::String>(
        "adapter/status", 10);

    // ==================== 创建定时器 ====================
    
    // 控制循环定时器（与Motor同频率）
    auto period = std::chrono::duration<double>(1.0 / control_rate_);
    control_timer_ = this->create_wall_timer(
        period, std::bind(&AdapterNode::onControlTimer, this));
    
    // 状态发布定时器（0.1Hz）
    status_timer_ = this->create_wall_timer(
        10s, std::bind(&AdapterNode::publishStatus, this));

    RCLCPP_INFO(this->get_logger(), 
        "Adapter Node initialized, control rate: %.1f Hz", control_rate_);
    RCLCPP_INFO(this->get_logger(), 
        "Head joints: %zu, Body joints: %zu", head_joints_.size(), body_joints_.size());
}

void AdapterNode::onWalkCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(walk_mutex_);
    updateJointState(msg, walk_degs_);
    walk_msg_count_++;
    
    RCLCPP_DEBUG(this->get_logger(), 
        "Received walk command: %zu joints", msg->name.size());
}

void AdapterNode::onActionCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    // Action开始，设置仲裁标志
    run_action_ = true;
    
    std::lock_guard<std::mutex> lock(action_mutex_);
    updateJointState(msg, action_degs_);
    action_msg_count_++;
    
    RCLCPP_INFO(this->get_logger(), 
        "Action started, received command: %zu joints", msg->name.size());
}

void AdapterNode::onScanCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(scan_mutex_);
    updateJointState(msg, scan_degs_);
    scan_msg_count_++;
    
    RCLCPP_DEBUG(this->get_logger(), 
        "Received scan command: %zu joints", msg->name.size());
}

void AdapterNode::onActionFinished(const std_msgs::msg::Bool::SharedPtr msg)
{
    if (msg->data) {
        run_action_ = false;

        // 将动作结束时的身体角度同步到 walk，否则无 walk 节点发指令时 walk_degs_
        // 仍为初始全零，merge 会立刻把全零发给 motor，表现为“动作做完立刻回零位”。
        {
            std::lock_guard<std::mutex> action_lock(action_mutex_);
            std::lock_guard<std::mutex> walk_lock(walk_mutex_);
            for (const auto & joint_name : body_joints_) {
                auto it = action_degs_.find(joint_name);
                if (it != action_degs_.end()) {
                    walk_degs_[joint_name] = it->second;
                }
            }
            action_degs_.clear();
        }

        RCLCPP_INFO(this->get_logger(), "Action finished, walk resumed");
    }
}

void AdapterNode::onControlTimer()
{
    // 合并关节角度
    auto merged = mergeJoints();
    
    if (!merged.name.empty()) {
        // 发布给Motor
        joint_cmd_pub_->publish(merged);
        output_msg_count_++;
    }
    
    // 发布仲裁状态
    auto status_msg = std_msgs::msg::Bool();
    status_msg.data = run_action_.load();
    action_running_pub_->publish(status_msg);
}

sensor_msgs::msg::JointState AdapterNode::mergeJoints()
{
    sensor_msgs::msg::JointState result;
    result.header.stamp = this->now();
    result.header.frame_id = "base_link";
    
    // ==================== 合并头部角度（ScanEngine，始终有效）====================
    {
        std::lock_guard<std::mutex> lock(scan_mutex_);
        for (const auto& joint_name : head_joints_) {
            auto it = scan_degs_.find(joint_name);
            if (it != scan_degs_.end()) {
                result.name.push_back(joint_name);
                result.position.push_back(it->second);
            }
        }
    }
    
    // ==================== 合并身体角度（Walk或Action）====================
    if (run_action_) {
        // Action优先
        std::lock_guard<std::mutex> lock(action_mutex_);
        for (const auto& joint_name : body_joints_) {
            auto it = action_degs_.find(joint_name);
            if (it != action_degs_.end()) {
                result.name.push_back(joint_name);
                result.position.push_back(it->second);
            }
        }
    } else {
        // Walk正常执行
        std::lock_guard<std::mutex> lock(walk_mutex_);
        for (const auto& joint_name : body_joints_) {
            auto it = walk_degs_.find(joint_name);
            if (it != walk_degs_.end()) {
                result.name.push_back(joint_name);
                result.position.push_back(it->second);
            }
        }
    }
    
    return result;
}

void AdapterNode::updateJointState(const sensor_msgs::msg::JointState::SharedPtr msg,
                                   std::map<std::string, double> &target_map)
{
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
        target_map[msg->name[i]] = msg->position[i];
    }
}

bool AdapterNode::isHeadJoint(const std::string &name) const
{
    return std::find(head_joints_.begin(), head_joints_.end(), name) != head_joints_.end();
}

bool AdapterNode::isBodyJoint(const std::string &name) const
{
    return std::find(body_joints_.begin(), body_joints_.end(), name) != body_joints_.end();
}

void AdapterNode::publishStatus()
{
    std::string status = "Adapter Status: ";
    status += "Walk msgs: " + std::to_string(walk_msg_count_) + ", ";
    status += "Action msgs: " + std::to_string(action_msg_count_) + ", ";
    status += "Scan msgs: " + std::to_string(scan_msg_count_) + ", ";
    status += "Output msgs: " + std::to_string(output_msg_count_) + ", ";
    status += "Action running: " + std::string(run_action_ ? "YES" : "NO");
    
    auto msg = std_msgs::msg::String();
    msg.data = status;
    status_pub_->publish(msg);
    
    RCLCPP_INFO(this->get_logger(), "%s", status.c_str());
}

} // namespace adapter
