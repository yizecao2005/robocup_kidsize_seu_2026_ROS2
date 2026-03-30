# WorldState.msg
#
# 作用：
# 从旧工程 WorldModel 中抽取出来的“跨节点状态接口”，
# 供 ROS2 下的 fsm_node 使用。
#
# 设计目标：
# 1. 先支持 search_ball / goto_ball / kick_ball / get_up / sl 这些核心状态
# 2. 尽量让 fsm_node 少做重复数学计算
# 3. 让 ROS2 版 FSM 的判断方式尽量接近旧工程原有逻辑
#
# 使用原则：
# - 这是“给 FSM 决策用”的状态接口，不是把旧 WorldModel 全部照搬出来
# - 优先放 FSM 高频使用的量
# - 原始量和常用派生量都保留，减少后续频繁改 msg


std_msgs/Header header
# 标准消息头
# header.stamp：这份 world_state 的生成时间
# header.frame_id：可选，一般可填 "world"、"map" 或留空
# 建议 fsm_node 后续用 header.stamp 做超时判断


# =========================================================
# 1) 基础状态
# =========================================================

int32 fall_direction
# 摔倒方向（对应旧工程 imu / FallDirection）
# 约定：
#   0  = FALL_NONE      没有摔倒
#   1  = FALL_FORWARD   向前摔
#  -1  = FALL_BACKWARD  向后摔
#   2  = FALL_LEFT      向左摔
#  -2  = FALL_RIGHT     向右摔
#
# FSM 典型用法：
#   fall_direction != 0  -> 切到 get_up


bool localization_time
# 是否进入定位流程
# 对应旧工程中的 WM->localization_time_
#
# FSM 典型用法：
#   localization_time == true -> 切到 sl（自定位状态）


bool valid
# 当前 world_state 是否有效
# true  表示这份状态可用于决策
# false 表示当前 world 数据不完整 / 不可信 / 不建议 FSM 使用
#
# FSM 可用法：
#   valid == false -> 发布 default_action / stop，防止乱跑


string debug_state
# 调试字段，可选
# world_node 可以往这里写一些调试信息，例如：
# "normal"
# "ball_lost"
# "localization_mode"
# "vision_timeout"
#
# 这个字段不是 FSM 必须使用的，只是为了调试方便


# =========================================================
# 2) 机器人自身状态
# =========================================================

float32 self_x
# 机器人当前全局 x 坐标（单位：米）
# 对应旧工程中的 self().global.x


float32 self_y
# 机器人当前全局 y 坐标（单位：米）
# 对应旧工程中的 self().global.y


float32 self_dir_deg
# 机器人当前朝向角（单位：度）
# 建议约定：
#   正前方为 0 度
#   左转为正
#   右转为负
#
# 对应旧工程中的 self().dir
#
# FSM 用法：
# - 判断自己当前朝向
# - 配合球门柱方向做“是否面向球门”的判断


bool self_stable
# 机器人当前是否处于稳定状态
# true  = 姿态稳定，可正常走路 / 做动作
# false = 姿态不稳定，建议保守处理
#
# 这个字段不是旧 FSM 必备字段，但非常实用
# 后续你可以在 get_up / kick_ball / walk 控制中使用它


# =========================================================
# 3) 球状态
# =========================================================

bool ball_seen
# 是否看到球
# 对应旧工程中的 ball().can_see
#
# FSM 典型用法：
#   false -> search_ball
#   true  -> goto_ball / kick_ball


float32 ball_self_x
# 球在机器人自身坐标系中的 x 坐标（单位：米）
# 约定：前方为正
#
# 对应旧工程中的 ball().self.x


float32 ball_self_y
# 球在机器人自身坐标系中的 y 坐标（单位：米）
# 约定：左侧为正，右侧为负
#
# 对应旧工程中的 ball().self.y


float32 ball_global_x
# 球在全局坐标系中的 x 坐标（单位：米）
# 对应旧工程中的 ball().global.x
#
# 如果当前没有全局球位置，也可以先填 0
# 但建议配合 ball_seen / valid 使用，避免误判


float32 ball_global_y
# 球在全局坐标系中的 y 坐标（单位：米）
# 对应旧工程中的 ball().global.y


float32 ball_distance
# 球到机器人自身的距离（单位：米）
# 建议由 world_node 提前算好：
#   sqrt(ball_self_x^2 + ball_self_y^2)
#
# FSM 高频使用字段：
# - search_ball -> goto_ball
# - goto_ball -> kick_ball
# - kick_ball 里的前后微调


float32 ball_dir_deg
# 球相对机器人正前方的方向角（单位：度）
# 建议由 world_node 提前算好：
#   atan2(ball_self_y, ball_self_x) -> 度
#
# 约定：
#   球在正前方 = 0 度
#   球在左边   = 正角
#   球在右边   = 负角
#
# FSM 高频使用字段：
# - 搜球时是否已经对准球
# - goto_ball 时是否需要先转向
# - 踢球前是否已经对准


float32 ball_forward
# 球相对机器人前后方向的位置量（单位：米）
# 一般可以直接与 ball_self_x 一致：
#   前方为正，后方为负
#
# 这个字段主要是为了让 kick_ball 状态代码更直观：
# - ball_forward 太大  -> 继续前进
# - ball_forward 太小  -> 稍微后退


float32 ball_lateral
# 球相对机器人左右方向的位置量（单位：米）
# 一般可以直接与 ball_self_y 一致：
#   左侧为正，右侧为负
#
# 这个字段主要是为了让 kick_ball 状态代码更直观：
# - ball_lateral 偏左 -> 向左调整
# - ball_lateral 偏右 -> 向右调整


bool ball_in_kick_range
# 球是否已经进入“可踢距离范围”
# 这个布尔量建议由 world_node 提前判断
#
# 例如可按经验阈值：
#   ball_distance < 0.35
#
# FSM 用法：
# - goto_ball 中判断是否可以准备踢球
#
# 注意：
# 这里只表示“距离够近”，不代表“踢球位姿已经完全合适”


bool ball_in_kick_pose
# 球是否已经进入“可踢位姿”
# 比 ball_in_kick_range 更严格
#
# 一般表示：
# - 球足够近
# - 球左右位置也比较合适
# - 已经接近可执行踢球动作的位置
#
# FSM 用法：
# - goto_ball -> kick_ball 的更严格条件
# - kick_ball 中判断是否可以真正触发 ActionTask


# =========================================================
# 4) 对方球门柱 / 球门信息
# =========================================================

bool opp_post_left_seen
# 是否看到对方左门柱
# true  = 当前视觉中检测到了左门柱
# false = 没检测到 / 数据无效


bool opp_post_right_seen
# 是否看到对方右门柱
# true  = 当前视觉中检测到了右门柱
# false = 没检测到 / 数据无效


bool opp_post_seen
# 是否至少看到了一个对方门柱
# 可由 world_node 根据左右门柱可见性综合得出：
#   opp_post_left_seen || opp_post_right_seen
#
# FSM 用法：
# - 在 sl / 自定位中判断是否已经看到门柱
# - 在 goto_ball 中决定是否能做更像原代码的朝向判断


float32 opp_post_left_x
# 对方左门柱在机器人自身坐标系中的 x 坐标（单位：米）
# 前方为正
#
# 如果当前没看到左门柱，这个值可以置 0
# 但必须结合 opp_post_left_seen 使用，不能单独判断


float32 opp_post_left_y
# 对方左门柱在机器人自身坐标系中的 y 坐标（单位：米）
# 左侧为正，右侧为负


float32 opp_post_right_x
# 对方右门柱在机器人自身坐标系中的 x 坐标（单位：米）
# 前方为正


float32 opp_post_right_y
# 对方右门柱在机器人自身坐标系中的 y 坐标（单位：米）
# 左侧为正，右侧为负


float32 opp_post_left_dir_deg
# 对方左门柱相对机器人正前方的方向角（单位：度）
# 建议 world_node 提前算好：
#   atan2(opp_post_left_y, opp_post_left_x) -> 度
#
# 用途：
# - 判断左门柱在机器人视野中的方位
# - 配合 self_dir_deg / 右门柱方向做球门夹角判断


float32 opp_post_right_dir_deg
# 对方右门柱相对机器人正前方的方向角（单位：度）
# 建议 world_node 提前算好：
#   atan2(opp_post_right_y, opp_post_right_x) -> 度


bool facing_opp_goal_between_posts
# 当前机器人朝向是否处于“对方左右门柱夹角之间”
#
# 这项非常适合让 world_node 提前给出，
# 因为旧工程 goto_ball 状态里就有类似逻辑：
#   机器人离球够近，并且朝向已经对准球门，
#   才允许切入 kick_ball
#
# true  = 当前朝向基本对准球门
# false = 当前朝向还不适合直接踢球
#
# 这样 fsm_node 里就不用反复写门柱角度比较逻辑


# =========================================================
# 5) 预留：后续可逐步扩展
# =========================================================
#
# 如果你以后需要继续贴近旧工程功能，
# 可以继续往这里扩展，比如：
# - game state
# - remote control flag
# - teammate / hear 信息
# - referee / gc 状态
# - action busy / walk ready 等
#
# 但当前阶段先不要乱加，
# 先保证这版能支撑：
#   get_up / search_ball / goto_ball / kick_ball / sl
#