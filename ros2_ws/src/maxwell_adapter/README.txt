MADT 节点
订阅的话题：
/walk/joint_commands (类型是sensor_msgs/JointState)
/action/joint_commands(类型是sensor_msgs/JointState)
/scan/joint_commands(类型是sensor_msgs/JointState)
/action/finished(类型是std_msgs/Bool)

发布的话题：
/joint_commands
代补充

编译：
colcon build --base-paths src/controller/adapter
