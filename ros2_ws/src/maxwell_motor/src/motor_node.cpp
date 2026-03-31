#include "motor_driver/motor_node.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <algorithm>
#include <sstream>
#include <iomanip>

using namespace std::chrono_literals;

MotorNode::MotorNode(const rclcpp::NodeOptions &options)
    : Node("motor_node", options)
    , port_handler_(nullptr)
    , packet_handler_(nullptr)
    , sync_write_(nullptr)
    , sync_read_(nullptr)
    , ping_id_(6)
    , start_time_(this->now())
{
    this->declare_parameter<bool>("mock_mode", true);
    this->declare_parameter<std::string>("device_name", "/dev/ttyUSB0");
    this->declare_parameter<int>("baudrate", 3000000);
    this->declare_parameter<double>("control_rate", 100.0);
    this->declare_parameter<double>("max_speed", 360.0);

    this->declare_parameter<std::vector<std::string>>("joint_names", {
        "jhead1", "jhead2",
        "jrshoulder1", "jrelbow",
        "jlshoulder1", "jlelbow",
        "jrhip3", "jrhip2", "jrhip1", "jrknee", "jrankle2", "jrankle1",
        "jlhip3", "jlhip2", "jlhip1", "jlknee", "jlankle2", "jlankle1"
    });

    mock_mode_ = this->get_parameter("mock_mode").as_bool();
    device_name_ = this->get_parameter("device_name").as_string();
    baudrate_ = this->get_parameter("baudrate").as_int();
    control_rate_ = this->get_parameter("control_rate").as_double();
    max_speed_ = this->get_parameter("max_speed").as_double();
    joint_names_ = this->get_parameter("joint_names").as_string_array();

    // 初始化 Robot 单例（解析机器人模型、动作、偏移量）
    std::string pkg_share = ament_index_cpp::get_package_share_directory("maxwell_common");
    std::string robot_file = this->declare_parameter<std::string>(
        "robot_file", pkg_share + "/data/model/robot.conf");
    std::string action_file = this->declare_parameter<std::string>(
        "action_file", pkg_share + "/data/action/acts1.conf");
    std::string offset_file = this->declare_parameter<std::string>(
        "offset_file", pkg_share + "/data/action/offset1.conf");

    RCLCPP_INFO(this->get_logger(), "Loading robot model: %s", robot_file.c_str());
    RCLCPP_INFO(this->get_logger(), "Loading offset file: %s", offset_file.c_str());
    robot::ROBOT->init(robot_file, action_file, offset_file);
    RCLCPP_INFO(this->get_logger(), "Robot model initialized, %zu joints loaded",
                robot::ROBOT->get_joint_map().size());

    ping_id_ = static_cast<uint8_t>(robot::ROBOT->get_joint("jrhip3")->jid_);

    for (size_t i = 0; i < joint_names_.size(); ++i) {
        const auto &name = joint_names_[i];
        current_positions_[name] = 0.0;
        target_positions_[name] = 0.0;
        current_velocities_[name] = 0.0;
        current_efforts_[name] = 0.0;
    }

    joint_states_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "joint_states", 10);

    joint_commands_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "joint_commands", 10,
        std::bind(&MotorNode::onJointCommand, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Motor Node initialized");
    RCLCPP_INFO(this->get_logger(), "Mock mode: %s", mock_mode_ ? "enabled" : "disabled");
    if (!mock_mode_) {
        RCLCPP_INFO(this->get_logger(), "Device: %s, Baudrate: %d",
                    device_name_.c_str(), baudrate_);
    }
    RCLCPP_INFO(this->get_logger(), "Control rate: %.1f Hz", control_rate_);
    RCLCPP_INFO(this->get_logger(), "Joint count: %zu", joint_names_.size());
}

MotorNode::~MotorNode()
{
    stop();
}

bool MotorNode::start()
{
    if (is_running_) {
        return true;
    }

    if (!mock_mode_) {
        if (!initDynamixel()) {
            RCLCPP_ERROR(this->get_logger(),
                "Failed to initialize Dynamixel, falling back to mock mode");
            mock_mode_ = true;
        }
    }

    is_running_ = true;
    control_thread_ = std::thread(&MotorNode::controlLoop, this);

    RCLCPP_INFO(this->get_logger(), "Motor Node started successfully [%s]",
                mock_mode_ ? "MOCK" : "REAL");
    return true;
}

void MotorNode::stop()
{
    is_running_ = false;

    if (control_thread_.joinable()) {
        control_thread_.join();
    }

    if (!mock_mode_) {
        closeDynamixel();
    }

    RCLCPP_INFO(this->get_logger(), "Motor Node stopped");
}

bool MotorNode::initDynamixel()
{
    port_handler_ = dynamixel::PortHandler::getPortHandler(device_name_.c_str());
    if (!port_handler_) {
        RCLCPP_ERROR(this->get_logger(), "Failed to create PortHandler");
        return false;
    }

    if (!port_handler_->openPort()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open port: %s", device_name_.c_str());
        port_handler_.reset();
        return false;
    }

    if (!port_handler_->setBaudRate(baudrate_)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to set baudrate: %d", baudrate_);
        port_handler_->closePort();
        port_handler_.reset();
        return false;
    }

    packet_handler_ = dynamixel::PacketHandler::getPacketHandler(2.0);
    if (!packet_handler_) {
        RCLCPP_ERROR(this->get_logger(), "Failed to create PacketHandler");
        port_handler_->closePort();
        port_handler_.reset();
        return false;
    }

    sync_write_ = new dynamixel::GroupSyncWrite(
        port_handler_, packet_handler_, ADDR_GOAL_POSITION, 4);
    sync_read_ = new dynamixel::GroupSyncRead(
        port_handler_, packet_handler_, ADDR_PRESENT_POSITION, 4);

    for (auto &j : robot::ROBOT->get_joint_map()) {
        sync_read_->addParam(static_cast<uint8_t>(j.second->jid_));
    }

    uint16_t model_number;
    uint8_t dxl_error;
    int dxl_comm_result = packet_handler_->ping(
        port_handler_, ping_id_, &model_number, &dxl_error);

    if (dxl_comm_result != COMM_SUCCESS) {
        RCLCPP_ERROR(this->get_logger(),
            "Ping failed for ID %d, check connection", ping_id_);
        closeDynamixel();
        return false;
    }

    RCLCPP_INFO(this->get_logger(),
        "Dynamixel initialized, found servo ID %d (Model: %d)",
        ping_id_, model_number);

    if (!enableTorque(true)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable torque");
        closeDynamixel();
        return false;
    }

    is_connected_ = true;
    return true;
}

void MotorNode::closeDynamixel()
{
    if (is_connected_) {
        enableTorque(false);
        is_connected_ = false;
    }

    if (sync_write_) {
        delete sync_write_;
        sync_write_ = nullptr;
    }
    if (sync_read_) {
        delete sync_read_;
        sync_read_ = nullptr;
    }
    if (port_handler_) {
        port_handler_->closePort();
        port_handler_.reset();
    }
    packet_handler_.reset();

    RCLCPP_INFO(this->get_logger(), "Dynamixel closed");
}

bool MotorNode::enableTorque(bool enable)
{
    uint8_t dxl_error = 0;
    bool success = true;

    for (auto &j : robot::ROBOT->get_joint_map()) {
        uint8_t id = static_cast<uint8_t>(j.second->jid_);
        int result = packet_handler_->write1ByteTxRx(
            port_handler_, id, ADDR_TORQUE_ENABLE, enable ? 1 : 0, &dxl_error);

        if (result != COMM_SUCCESS) {
            RCLCPP_WARN(this->get_logger(),
                "Failed to set torque for ID %d", id);
            success = false;
        }
    }

    RCLCPP_INFO(this->get_logger(), "Torque %s for all joints",
                enable ? "enabled" : "disabled");
    return success;
}

uint8_t MotorNode::getJointId(const std::string &name)
{
    try {
        return static_cast<uint8_t>(robot::ROBOT->get_joint(name)->jid_);
    } catch (...) {
        RCLCPP_WARN(this->get_logger(), "Joint '%s' not found in robot model", name.c_str());
        return 0;
    }
}

bool MotorNode::readPositions()
{
    int dxl_comm_result = sync_read_->txRxPacket();

    if (dxl_comm_result != COMM_SUCCESS) {
        return false;
    }

    std::map<int, float> real_degs;

    for (auto &j : robot::ROBOT->get_joint_map())
    {
        uint8_t id = static_cast<uint8_t>(j.second->jid_);

        if (sync_read_->isAvailable(id, ADDR_PRESENT_POSITION, 4)) {
            uint32_t raw_pos = sync_read_->getData(id, ADDR_PRESENT_POSITION, 4);
            double raw_deg = (static_cast<int32_t>(raw_pos) - ZERO_POS) * POS_TO_DEG;
            double logical_deg = raw_deg / j.second->inverse_ - j.second->offset_;

            real_degs[j.second->jid_] = static_cast<float>(logical_deg);

            std::lock_guard<std::mutex> lock(data_mutex_);
            current_positions_[j.first] = logical_deg;
        } else {
            std::lock_guard<std::mutex> lock(data_mutex_);
            current_positions_[j.first] = j.second->get_deg(); //此处有待商榷。我怀疑joint结构体里没有存储角度。不过这个read函数本来也暂时用不到
        }
    }

    robot::ROBOT->set_real_degs(real_degs);
    return true;
}

bool MotorNode::writePositions()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    sync_write_->clearParam();

    for (auto &j : robot::ROBOT->get_joint_map())
    {
        const std::string &name = j.first;
        auto it = target_positions_.find(name);
        if (it == target_positions_.end()) continue;

        double target_deg = it->second;
        float deg = j.second->inverse_ * (static_cast<float>(target_deg) + j.second->offset_);
        int32_t pos = static_cast<int32_t>(deg * DEG_TO_POS) + ZERO_POS;
        pos = std::clamp(pos, 0, 4095);

        uint8_t param[4];
        param[0] = DXL_LOBYTE(DXL_LOWORD(pos));
        param[1] = DXL_HIBYTE(DXL_LOWORD(pos));
        param[2] = DXL_LOBYTE(DXL_HIWORD(pos));
        param[3] = DXL_HIBYTE(DXL_HIWORD(pos));

        if (!sync_write_->addParam(static_cast<uint8_t>(j.second->jid_), param)) {
            RCLCPP_WARN(this->get_logger(), "Failed to add param for ID %d", j.second->jid_);
        }
    }

    int dxl_comm_result = sync_write_->txPacket();
    return (dxl_comm_result == COMM_SUCCESS);
}

void MotorNode::controlLoop()
{
    auto period = std::chrono::duration<double>(1.0 / control_rate_);
    const int log_interval_ticks = std::max(1, static_cast<int>(control_rate_));
    int led_counter = 0;

    while (is_running_) {
        auto start = std::chrono::steady_clock::now();

        if (mock_mode_) {
            updateMockPositions();
        } else {
            // if (readPositions()) {
            //     is_connected_ = true;
            // } else {
            //     if (is_connected_) {
            //         RCLCPP_WARN(this->get_logger(), "Failed to read positions");
            //         is_connected_ = false;
            //     }
            // }

            if (!writePositions()) {
                RCLCPP_WARN(this->get_logger(), "Failed to write positions");
            }

            if (++led_counter >= static_cast<int>(control_rate_)) {
                led_counter = 0;
            }
        }

        publishJointStates();

        loop_count_++;
        if (loop_count_ % log_interval_ticks == 0) {
            auto elapsed = (this->now() - start_time_).seconds();
            double actual_rate = loop_count_ / elapsed;
            (void)actual_rate;
            logTargetPositions();
        }

        auto end = std::chrono::steady_clock::now();
        auto elapsed = end - start;
        if (elapsed < period) {
            std::this_thread::sleep_for(period - elapsed);
        }
    }
}

void MotorNode::logTargetPositions()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "target_positions(deg): ";

    for (size_t i = 0; i < joint_names_.size(); ++i) {
        const auto & name = joint_names_[i];
        const auto it = target_positions_.find(name);
        const double val = (it != target_positions_.end()) ? it->second : 0.0;

        if (i > 0) {
            oss << ", ";
        }
        oss << name << "=" << val;
    }

    oss << "\njoint inverse_/offset_ (from robot model): ";
    for (size_t i = 0; i < joint_names_.size(); ++i) {
        const auto &name = joint_names_[i];
        if (i > 0) {
            oss << ", ";
        }
        try {
            auto jp = robot::ROBOT->get_joint(name);
            oss << name << "[inv=" << std::setprecision(4) << jp->inverse_
                << ",off=" << jp->offset_ << std::setprecision(2) << "]";
        } catch (...) {
            oss << name << "[inv=?,off=?]";
        }
    }

    RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
}

void MotorNode::updateMockPositions()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    double dt = 1.0 / control_rate_;

    for (const auto &name : joint_names_) {
        double current = current_positions_[name];
        double target = target_positions_[name];

        double max_delta = max_speed_ * dt;
        double delta = target - current;
        delta = std::clamp(delta, -max_delta, max_delta);

        double new_pos = current + delta;

        current_positions_[name] = new_pos;
        current_velocities_[name] = delta / dt;
        current_efforts_[name] = delta * 0.1;
    }
}

void MotorNode::publishJointStates()
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";

    for (const auto &name : joint_names_) {
        msg.name.push_back(name);
        //msg.position.push_back(current_positions_[name] * M_PI / 180.0);
        msg.position.push_back(target_positions_[name] * M_PI / 180.0);
        msg.velocity.push_back(current_velocities_[name] * M_PI / 180.0);
        msg.effort.push_back(current_efforts_[name]);
    }

    joint_states_pub_->publish(msg);
}

void MotorNode::onJointCommand(const sensor_msgs::msg::JointState::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(data_mutex_);

    for (size_t i = 0; i < msg->name.size(); ++i) {
        const std::string &name = msg->name[i];

        if (target_positions_.find(name) != target_positions_.end()) {
            double target_deg = msg->position[i] * 180.0 / M_PI;
            target_positions_[name] = target_deg;
        }
    }

    RCLCPP_DEBUG(this->get_logger(), "Received joint command with %zu joints", msg->name.size());
}
