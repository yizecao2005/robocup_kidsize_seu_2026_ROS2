# Dynamixel SDK 使用说明

## 概述

Motor 节点现在支持两种模式：
- **模拟模式** (`mock_mode:=true`)：无需硬件，用于算法开发
- **真实模式** (`mock_mode:=false`)：通过项目内嵌的 Dynamixel SDK 控制真实舵机

## 重要变更

### 使用项目内嵌的 Dynamixel SDK

本项目使用原代码中自带的 Dynamixel SDK（位于 `controller/drivers/dynamixel`），**不需要**额外安装 ROS 的 dynamixel_sdk 包。

### Ubuntu 版本

- **开发环境**：Ubuntu 22.04
- **机器人上位机**：Ubuntu 22.04（已统一）

## 硬件要求

### 1. 硬件连接

```
上位机 (Jetson/PC) - Ubuntu 22.04
    │
    │ USB
    ▼
USB2D2 / U2D2 (USB转TTL)
    │
    │ TTL 总线 (3Mbps)
    ▼
舵机 5-22 (并联)
```

### 2. 舵机 ID 配置

根据 `robot.conf`，舵机 ID 分配如下：

| ID | 关节名 | 部位 |
|----|--------|------|
| 5 | jhead2 | 头部俯仰 |
| 6 | jhead1 | 头部偏航 |
| 7 | jrshoulder1 | 右肩 |
| 8 | jrelbow | 右肘 |
| 9 | jlshoulder1 | 左肩 |
| 10 | jlelbow | 左肘 |
| 11 | jrhip3 | 右髋旋转 |
| 12 | jrhip2 | 右髋外展 |
| 13 | jrhip1 | 右髋俯仰 |
| 14 | jrknee | 右膝 |
| 15 | jrankle2 | 右踝俯仰 |
| 16 | jrankle1 | 右踝滚动 |
| 17 | jlhip3 | 左髋旋转 |
| 18 | jlhip2 | 左髋外展 |
| 19 | jlhip1 | 左髋俯仰 |
| 20 | jlknee | 左膝 |
| 21 | jlankle2 | 左踝俯仰 |
| 22 | jlankle1 | 左踝滚动 |

### 3. 波特率设置

所有舵机必须设置为 **3 Mbps**：
- 使用 Dynamixel Wizard 2.0 配置
- 或使用 ROS 节点自动配置（当前版本假设已配置好）

## 编译说明

### 自动包含 Dynamixel SDK

CMakeLists.txt 已配置为自动包含项目内的 Dynamixel SDK：

```cmake
set(DYNAMIXEL_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../controller/drivers/dynamixel")
set(DYNAMIXEL_SDK_SOURCES
  ${DYNAMIXEL_SDK_DIR}/port_handler.cpp
  ${DYNAMIXEL_SDK_DIR}/port_handler_linux.cpp
  ${DYNAMIXEL_SDK_DIR}/packet_handler.cpp
  ...
)
```

### 编译命令

```bash
cd ~/unirobot_ros2
colcon build --base-paths src/motor_driver
```

## 使用方法

### 1. 检查设备

```bash
# 连接 USB2D2 后
ls -l /dev/ttyUSB0

# 如果没有权限
sudo chmod 666 /dev/ttyUSB0
# 或永久添加用户到 dialout 组
sudo usermod -a -G dialout $USER
# 重新登录生效
```

### 2. 启动真实舵机模式

```bash
ros2 run motor_driver motor_node --ros-args \
  -p mock_mode:=false \
  -p device_name:="/dev/ttyUSB0" \
  -p baudrate:=3000000 \
  -p control_rate:=100.0
```

**预期输出**：
```
[INFO] [motor_node]: Motor Node initialized
[INFO] [motor_node]: Mock mode: disabled
[INFO] [motor_node]: Device: /dev/ttyUSB0, Baudrate: 3000000
[INFO] [motor_node]: Control rate: 100.0 Hz
[INFO] [motor_node]: Joint count: 18
[INFO] [motor_node]: Dynamixel initialized, found servo ID 11 (Model: 1060)
[INFO] [motor_node]: Torque enabled for all joints
[INFO] [motor_node]: Motor Node started successfully [REAL]
[INFO] [motor_node]: Control loop: 100 iterations, actual rate: 100.0 Hz [ONLINE]
```

### 3. 发送控制命令

```bash
# 控制头部转动
ros2 topic pub /joint_commands sensor_msgs/msg/JointState "{
  name: ['jhead1', 'jhead2'],
  position: [0.5, -0.3]
}"

# 控制左腿抬起
ros2 topic pub /joint_commands sensor_msgs/msg/JointState "{
  name: ['jlhip1', 'jlknee'],
  position: [-0.5, 1.0]
}"
```

### 4. 查看当前状态

```bash
# 使用格式化查看器
ros2 run motor_driver joint_state_viewer

# 或原始数据
ros2 topic echo /joint_states
```

## 调试方法

### 1. 检测连接问题

```bash
# 检查串口设备
ls /dev/ttyUSB*
dmesg | grep ttyUSB

# 使用 Dynamixel Wizard 测试
# https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/
```

### 2. 常见问题

#### 问题1：无法打开串口
```
[ERROR] Failed to open port: /dev/ttyUSB0
```
**解决**：
```bash
sudo chmod 666 /dev/ttyUSB0
# 或检查设备是否连接
lsusb
```

#### 问题2：Ping 失败
```
[ERROR] Ping failed for ID 11, check connection
```
**解决**：
- 检查舵机电源（12V 供电）
- 检查 TTL 线连接
- 使用 Dynamixel Wizard 扫描舵机

#### 问题3：读取位置失败
```
[WARN] Failed to read positions
```
**解决**：
- 检查波特率是否匹配（3Mbps）
- 检查舵机 ID 是否正确
- 可能是总线干扰，检查接线

### 3. 安全注意事项

⚠️ **警告**：
1. **首次测试前，确保机器人固定在支架上**，防止摔倒
2. **先使用 mock_mode 验证算法**，再切换到真实模式
3. **设置合理的角度限制**，避免舵机超限损坏
4. **紧急情况下**，可以直接切断电源

## 性能指标

| 指标 | 数值 | 说明 |
|------|------|------|
| 控制频率 | 100 Hz | 每 10ms 更新一次 |
| 通信延迟 | ~2 ms | 批量读写耗时 |
| 角度精度 | ~0.09° | 4096 位置分辨率 |
| 角度范围 | ±180° | 覆盖所有关节 |

## 代码结构

```
motor_node.cpp
├── initDynamixel()      # 初始化 SDK，打开串口
├── closeDynamixel()     # 关闭连接，释放资源
├── enableTorque()       # 使能/失能力矩
├── readPositions()      # 批量读取当前位置
├── writePositions()     # 批量写入目标位置
├── controlLoop()        # 主控制循环
│   ├── 真实模式：read -> control -> write
│   └── 模拟模式：updateMockPositions
└── publishJointStates() # 发布 ROS2 话题
```

## 与原代码对比

| 功能 | 原代码 | ROS2 版本 |
|------|--------|-----------|
| 初始化 | `Motor::open()` | `initDynamixel()` |
| 发送位置 | `set_gpos()` | `writePositions()` |
| 读取位置 | `read_all_pos()` | `readPositions()` |
| 力矩控制 | `set_torq()` | `enableTorque()` |
| 控制循环 | `Motor::run()` | `controlLoop()` |
| 输出方式 | `notify(SENSOR_MOTOR)` | `publishJointStates()` |
| SDK 来源 | 项目内嵌 | 项目内嵌（复用）|

## 未来改进

1. **添加电压监测**：读取舵机电压，检测低电量
2. **添加温度监测**：防止舵机过热
3. **添加错误恢复**：通信失败时自动重连
4. **添加轨迹平滑**：速度/加速度限制
5. **支持多总线**：多条舵机总线并行控制
