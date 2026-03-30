#ifndef __MOTOR_NODE_HPP
#define __MOTOR_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <vector>
#include <map>
#include <thread>
#include <atomic>
#include <mutex>

#include "dynamixel_sdk.h"
#include "maxwell_common/robot/robot.hpp"

/**
 * @brief ROS2 Motor 节点类
 * 
 * 功能：
 * 1. 接收目标关节位置（/joint_commands）
 * 2. 发布实际关节状态（/joint_states）
 * 3. 支持模拟模式（无硬件测试）
 * 4. 模拟真实电机的响应延迟和限制
 */
class MotorNode : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     */
    explicit MotorNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
    
    /**
     * @brief 析构函数
     */
    ~MotorNode();

    /**
     * @brief 启动电机控制
     */
    bool start();

    /**
     * @brief 停止电机控制
     */
    void stop();

private:
    /**
     * @brief 控制循环线程
     */
    void controlLoop();

    /**
     * @brief 发布关节状态
     */
    void publishJointStates();

    /**
     * @brief 处理目标位置命令
     */
    void onJointCommand(const sensor_msgs::msg::JointState::SharedPtr msg);

    /**
     * @brief 更新模拟电机位置（向目标位置移动）
     */
    void updateMockPositions();

    /**
     * @brief 每秒打印一次目标关节角（度）
     */
    void logTargetPositions();

    /**
     * @brief 限制关节角度范围
     */
    double limitJointAngle(const std::string &name, double angle);

    /**
     * @brief 检查是否连接（模拟模式始终返回 true）
     */
    bool isConnected() const;

    /**
     * @brief 获取关节对应的舵机ID
     */
    uint8_t getJointId(const std::string &name);

    // ============== ROS2 发布者和订阅者 ==============
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_commands_sub_;

    // ============== 参数 ==============
    bool mock_mode_;                    // 模拟模式
    std::string device_name_;           // 串口设备（真实模式）
    int baudrate_;                      // 波特率
    double control_rate_;               // 控制频率（Hz）
    double max_speed_;                  // 最大关节速度（度/秒）
    std::vector<std::string> joint_names_;  // 关节名称列表
    std::map<std::string, std::pair<double, double>> joint_limits_;  // 关节限制（min, max）

    // ============== 状态数据 ==============
    std::map<std::string, double> current_positions_;   // 当前位置
    std::map<std::string, double> target_positions_;    // 目标位置
    std::map<std::string, double> current_velocities_;  // 当前速度
    std::map<std::string, double> current_efforts_;     // 当前力矩

    // ============== 线程控制 ==============
    std::atomic_bool is_running_{false};
    std::thread control_thread_;
    std::mutex data_mutex_;

    // ============== Dynamixel SDK ==============
    bool initDynamixel();              // 初始化 SDK
    void closeDynamixel();             // 关闭连接
    bool enableTorque(bool enable);    // 使能/失能力矩
    bool readPositions();              // 读取实际位置
    bool writePositions();             // 写入目标位置
    
    std::shared_ptr<dynamixel::PortHandler> port_handler_;      // 串口处理器
    std::shared_ptr<dynamixel::PacketHandler> packet_handler_;  // 数据包处理器
    dynamixel::GroupSyncWrite *sync_write_;                     // 批量写入器
    dynamixel::GroupSyncRead *sync_read_;                       // 批量读取器
    
    std::atomic_bool is_connected_{false};           // 连接状态
    uint8_t ping_id_;                                // 用于检测连接的舵机ID
    
    // 角度转换常量
    static constexpr double DEG_TO_POS = 4096.0 / 360.0;  // 度转位置值
    static constexpr double POS_TO_DEG = 360.0 / 4096.0;  // 位置值转度
    static constexpr int ZERO_POS = 2048;                  // 中间位置
    
    // 舵机寄存器地址（Protocol 2.0）
    static constexpr uint8_t ADDR_TORQUE_ENABLE = 64;
    static constexpr uint8_t ADDR_LED = 65;
    static constexpr uint8_t ADDR_GOAL_POSITION = 116;
    static constexpr uint8_t ADDR_PRESENT_POSITION = 132;
    static constexpr uint8_t ADDR_PRESENT_VOLTAGE = 144;
    
    // ============== 统计 ==============
    int loop_count_ = 0;
    rclcpp::Time start_time_;
};

#endif // __MOTOR_NODE_HPP
