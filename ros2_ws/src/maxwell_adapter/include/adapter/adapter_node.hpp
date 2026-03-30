/**
 * @file adapter_node.hpp
 * @brief MADT ROS2节点 - 运动指令仲裁与合并
 * 
 * 功能：
 * 1. 接收多个运动引擎的关节角度指令（Walk/Action/Scan）
 * 2. 仲裁：Action执行时阻止Walk指令
 * 3. 合并：合并头部和身体角度，统一发送给Motor
 * 4. 状态监控：发布当前仲裁状态
 */

#ifndef __ADAPTER_NODE_HPP
#define __ADAPTER_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include <string>
#include <map>
#include <mutex>
#include <atomic>
#include <vector>

namespace adapter
{

/**
 * @brief 运动指令仲裁节点
 * 
 * 替代原MADT（Adapter）类的ROS2实现
 * 负责协调WalkEngine、ActionEngine和ScanEngine的指令输出
 */
class AdapterNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     * @param options 节点选项
     */
    explicit AdapterNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    
    /**
     * @brief 析构函数
     */
    ~AdapterNode() = default;

private:
    // ==================== ROS2 回调函数 ====================
    
    /**
     * @brief 处理WalkEngine的关节指令
     */
    void onWalkCommand(const sensor_msgs::msg::JointState::SharedPtr msg);
    
    /**
     * @brief 处理ActionEngine的关节指令
     */
    void onActionCommand(const sensor_msgs::msg::JointState::SharedPtr msg);
    
    /**
     * @brief 处理ScanEngine的头部关节指令
     */
    void onScanCommand(const sensor_msgs::msg::JointState::SharedPtr msg);
    
    /**
     * @brief 处理动作完成信号
     */
    void onActionFinished(const std_msgs::msg::Bool::SharedPtr msg);
    
    /**
     * @brief 定时发布合并后的关节指令
     */
    void onControlTimer();
    
    /**
     * @brief 发布仲裁状态（用于调试）
     */
    void publishStatus();

    // ==================== 内部工具函数 ====================
    
    /**
     * @brief 判断关节是否为头部关节
     */
    bool isHeadJoint(const std::string &name) const;
    
    /**
     * @brief 判断关节是否为身体关节
     */
    bool isBodyJoint(const std::string &name) const;
    
    /**
     * @brief 合并头部和身体角度
     * @return 合并后的关节状态
     */
    sensor_msgs::msg::JointState mergeJoints();
    
    /**
     * @brief 更新内部关节状态
     */
    void updateJointState(const sensor_msgs::msg::JointState::SharedPtr msg, 
                          std::map<std::string, double> &target_map);

    // ==================== ROS2 发布者和订阅者 ====================
    
    // 输入：各引擎指令
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr walk_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr action_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr scan_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr action_finished_sub_;
    
    // 输出：合并后的指令给Motor
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_pub_;
    
    // 状态发布（调试用）
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr action_running_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    
    // 定时器
    rclcpp::TimerBase::SharedPtr control_timer_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    // ==================== 状态数据 ====================
    
    // 仲裁状态
    std::atomic<bool> run_action_{false};
    
    // 关节状态缓存
    std::map<std::string, double> walk_degs_;      // WalkEngine输出的身体角度
    std::map<std::string, double> action_degs_;    // ActionEngine输出的身体角度
    std::map<std::string, double> scan_degs_;      // ScanEngine输出的头部角度
    
    // 保护关节状态的互斥锁
    mutable std::mutex walk_mutex_;
    mutable std::mutex action_mutex_;
    mutable std::mutex scan_mutex_;
    
    // 配置参数
    double control_rate_;           // 控制频率（Hz）
    int action_timeout_ms_;         // Action超时时间（毫秒）
    
    // 头部关节名称列表（用于区分头部和身体）
    std::vector<std::string> head_joints_;
    std::vector<std::string> body_joints_;
    
    // 统计信息
    int walk_msg_count_{0};
    int action_msg_count_{0};
    int scan_msg_count_{0};
    int output_msg_count_{0};
};

} // namespace adapter

#endif // __ADAPTER_NODE_HPP
