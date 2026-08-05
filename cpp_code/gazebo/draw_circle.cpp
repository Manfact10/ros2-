/**
 * @file draw_circle.cpp
 * @brief 麦克纳姆轮机器人画圆运动控制节点（C++版）
 *
 * ============================================================================
 * 功能概述
 * ============================================================================
 * 本节点实现"以小车起点为圆心画圆"的运动控制功能，整体分为两个阶段：
 *
 *   阶段 1（MOVE_TO_CIRCLE）：
 *     从起点（圆心）直线前进一段距离（等于半径 R），到达圆周上。
 *     为避免惯性冲过圆周，在接近目标时做线性减速。
 *
 *   阶段 2（DRAW_CIRCLE）：
 *     围绕起点做圆周运动，直到累计极角达到 2π（一整圈）。
 *     使用极坐标反馈控制律，实时将径向误差（r - R）控制在 ±5% 以内。
 *
 * ============================================================================
 * 坐标系与符号约定
 * ============================================================================
 *   - 圆心：机器人启动时里程计首次回传的位置 (cx, cy)，由 center_x_/center_y_ 保存
 *   - 极径 r：机器人当前位置到圆心的欧几里得距离，r = √((x-cx)² + (y-cy)²)
 *   - 极角 α：从 +x 轴逆时针旋转到向量 (x-cx, y-cy) 的角度，α = atan2(y-cy, x-cx)
 *   - 航向 yaw：机器人自身朝向（+x 为 0，逆时针为正），来自里程计四元数
 *   - 逆时针画圆：ROS 右手坐标系下，极角单调递增，对应圆周切向为 α + π/2
 *
 * ============================================================================
 * 圆周跟踪控制律（前馈 + PID 负反馈）
 * ============================================================================
 *   1. 计算径向误差：e_r = r - R
 *        e_r > 0 表示机器人漂出圆周（远离圆心）
 *        e_r < 0 表示机器人落入圆内（靠近圆心）
 *
 *   2. 计算期望航向：
 *        yaw_desired = 切向方向（α + π/2） + 径向修正角 β
 *        β = atan2(e_r, R)
 *
 *      物理含义：
 *        · 切向方向 α + π/2：机器人沿圆周逆时针走时应有的航向
 *        · 修正角 β 的作用（关键：负反馈）：
 *            当 e_r > 0（远离圆心），β > 0 → yaw_desired 偏向圆心 → 机器人朝圆心拐
 *            当 e_r < 0（靠近圆心），β < 0 → yaw_desired 偏向外侧 → 机器人向外拐
 *        · 使用 atan2 而非线性 (e_r/R)，在 e_r 很大时仍保持平滑（不会过度偏转）。
 *
 *      几何验证（机器人在 (R+δ, 0)，圆心在原点）：
 *        α = 0, 切向 = π/2（朝向 +y），β = atan2(δ, R) > 0
 *        yaw_desired = π/2 + β > π/2，即朝向第二象限，朝圆心（-x 方向）偏转 ✓
 *
 *   3. 计算航向误差：Δyaw = normalize(yaw_desired - yaw_current)
 *        归一化到 [-π, π] 以避免 ±π 跳变造成的错误修正。
 *
 *   4. 角速度指令：ω = v/R + PID（前馈 + 三环反馈）
 *        · v/R：前馈项，理想匀速圆周运动所需的恒定角速度（机器人走在
 *          理想圆上时仅此项即可，无需反馈）
 *        · P 项 kp · Δyaw：航向误差比例修正，把实际航向拉回期望航向。
 *          kp = 4.0（原 k_yaw，保持不变），越大修正越快，
 *          过大（>7）可能引起振荡。
 *        · I 项 ki · ∫e_r dt：累积历史径向误差，消除稳态误差。
 *          ki = 1.5（保持不变），kp 保持适中保证稳定性，
 *          积分项负责把 e_r 压到 0。
 *        · D 项 kd · d(Δyaw)/dt：航向误差变化率微分修正，抑制 P 项
 *          引起的超调与振荡，提高动态响应品质。kd = 0.1（新增可调），
 *          过大会放大噪声导致抖动。
 *
 *   5. 角速度限幅：ω ∈ [-Ω_max, Ω_max]
 *        Ω_max = max(3·v/R, 3.0)
 *        防止 Gazebo 的麦克纳姆驱动插件对大角速度进行饱和截断导致
 *        实际旋转低于期望、长期累积偏差而失控。
 *
 * ============================================================================
 * 完成判断
 * ============================================================================
 *   累计极角变化量 |Δα_accumulated| ≥ 2π，则认为画满一整圈。
 *   Δα_accumulated 通过每帧求当前 α 与上一帧 α_last 的差并归一化得到，
 *   这样即便极角本身发生 2π 跳变（过 0 点）也能正确累加。
 *
 * ============================================================================
 * 使用方法
 * ============================================================================
 *   交互式输入半径：
 *     ros2 run bme_gazebo_basics draw_circle_cpp
 *
 *   通过参数指定半径和线速度（推荐）：
 *     ros2 run bme_gazebo_basics draw_circle_cpp \
 *       --ros-args -p radius:=2.0 -p linear_speed:=0.3
 *
 *   运行期间每秒打印一次径向误差，方便实时观察是否在 5% 以内。
 *   完成后会打印最大径向误差、终点距离圆心误差并判断是否合格。
 *
 * ============================================================================
 * 调参建议（若实测径向误差超过 5%）
 * ============================================================================
 *   · 降低 linear_speed：线速度越小越容易精确跟踪（如 0.2 m/s）
 *   · 增大 kp：加快航向修正（如 4.0），过大（>7）可能振荡
 *   · 调节 ki：积分增益，消除稳态误差（如 1.5），过大可能过冲
 *   · 调节 kd：微分增益，抑制超调振荡（如 0.1），过大放大噪声
 *   · 积分饱和限制 integral_max：防止启动时积分累积过大（如 0.5）
 *   · 提高控制频率：当前 50Hz（20ms），若仿真器性能好可改为 100Hz
 */

#include <rclcpp/rclcpp.hpp>              // ROS2 C++ 核心库（节点、日志、参数、定时器等）
#include <geometry_msgs/msg/twist.hpp>    // 速度指令消息（linear 线速度 + angular 角速度）
#include <geometry_msgs/msg/pose_stamped.hpp>  // 带时间戳+坐标系的位姿（用于轨迹消息元素）
#include <nav_msgs/msg/odometry.hpp>      // 里程计消息（位置+姿态+速度估计）
#include <nav_msgs/msg/path.hpp>          // 轨迹路径消息（一连串 PoseStamped，RViz2 可视化）
#include <cmath>                          // 数学函数：sin/cos/atan2/hypot/M_PI 等
#include <iostream>                       // 标准输入输出（交互式输入半径）
#include <string>                         // std::string（处理输入字符串）

/**
 * @class DrawCircle
 * @brief 画圆运动控制器，继承自 rclcpp::Node
 *
 * 使用内部状态机驱动机器人，流程为：
 *
 *   ┌────────┐  收到首帧里程计   ┌─────────────────┐  走够半径 R   ┌──────────────┐
 *   │  IDLE  │ ──────────────▶ │ MOVE_TO_CIRCLE  │ ───────────▶ │ DRAW_CIRCLE  │
 *   └────────┘                  └─────────────────┘               └──────┬───────┘
 *                                                                          │ 累计极角 ≥ 2π
 *                                                                          ▼
 *                                                                    ┌──────────┐
 *                                                                    │   DONE   │
 *                                                                    └──────────┘
 *
 * 各状态说明：
 *   · IDLE            ：等待 /odom 消息，不发送速度指令
 *   · MOVE_TO_CIRCLE  ：从圆心直线前进到圆周上，接近目标时线性减速
 *   · DRAW_CIRCLE     ：极坐标反馈控制绕圆心画圆，直至累计极角 ≥ 2π
 *   · DONE            ：画圆完成，保持零速度，输出误差统计
 */
class DrawCircle : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数：创建节点 "draw_circle" 并完成全部初始化
     *
     * 执行顺序：
     *   ① 声明并读取 ROS2 参数（radius、linear_speed）
     *   ② 若 radius ≤ 0，则通过 stdin 交互式输入半径
     *   ③ 创建 /cmd_vel、/trajectory 两个发布器
     *   ④ 创建 /odom 订阅器，回调中更新位姿、发布轨迹、触发启动
     *   ⑤ 创建 50Hz 定时器，周期性调用 control_loop() 进行状态机+控制律计算
     *   ⑥ 初始化所有状态机变量，打印参数摘要
     */
    DrawCircle() : Node("draw_circle")
    {
        // ====================================================================
        // ① 声明并读取 ROS2 参数
        // ====================================================================
        // radius ：圆半径（米），默认值 -1.0 表示需要交互式输入
        // 注意：使用 double 类型以支持非整数半径（如 1.5m）
        this->declare_parameter("radius", -1.0);

        // linear_speed ：直线前进与圆周运动共用的前进线速度（m/s）
        // 默认 0.9 m/s，高速下配合积分项可达到 5% 以内误差。
        // 速度越大，圆周跟踪误差越大；若超 5% 误差，优先尝试降低此值。
        this->declare_parameter("linear_speed", 0.9);

        // ====================================================================
        // 阶段 1 减速参数
        // ====================================================================
        // a_decel ：阶段 1 减速度（m/s²），用于平方根减速到 0
        //   · 1.5 m/s² 是麦克纳姆轮中等保守值，不打滑
        //   · 调大刹车更猛但可能打滑；调小需要更长减速段
        this->declare_parameter("a_decel", 1.5);

        // ====================================================================
        // PID 参数（前馈 + PID 三环控制律）
        // ====================================================================
        // kp ：比例增益，作用于航向误差 Δyaw（原 k_yaw = 4.0，保持不变）
        //   · 4.0 兼顾修正速度与稳定性，过大（>7）可能引起振荡
        this->declare_parameter("kp", 4.0);

        // k_i ：积分增益，累积径向误差 e_r 消除稳态偏差
        //   · 1.5 可在一圈内把 5% 误差压到 3% 以内
        //   · 过大（>3.0）易过冲振荡；过小收敛慢（一圈内压不下误差）
        this->declare_parameter("k_i", 1.5);

        // kd ：微分增益，作用于航向误差变化率 d(Δyaw)/dt，抑制超调振荡
        //   · 0.1 为默认值，可调；过大会放大里程计噪声导致抖动
        this->declare_parameter("kd", 0.1);

        // integral_max ：积分项饱和上限（rad/s），防止启动时积分累积过大
        //   · 0.5 rad/s 足以补偿 Gazebo 插件 9% 的角速度衰减
        //   · 过大失去保护作用；过小可能压不下稳态误差
        this->declare_parameter("integral_max", 0.5);

        // 读取参数实际值并保存到成员变量
        double radius_param = this->get_parameter("radius").as_double();
        linear_speed_ = this->get_parameter("linear_speed").as_double();
        a_decel_      = this->get_parameter("a_decel").as_double();
        kp_           = this->get_parameter("kp").as_double();
        k_i_          = this->get_parameter("k_i").as_double();
        kd_           = this->get_parameter("kd").as_double();
        integral_max_ = this->get_parameter("integral_max").as_double();

        // ====================================================================
        // ② 交互式输入半径（当参数未指定时）
        // ====================================================================
        if (radius_param <= 0) {
            // 标准输出提示用户输入，使用 std::cout 而非 RCLCPP 以便与用户交互
            std::cout << "请输入圆的半径（米）: ";
            std::string input;
            // 读取一整行（允许输入前后带空格）
            std::getline(std::cin, input);
            try {
                // 字符串 → double 转换，stod 可识别 "1.5" "-.3" 等常见写法
                radius_ = std::stod(input);
                if (radius_ <= 0) {
                    RCLCPP_WARN(this->get_logger(),
                                "输入半径必须为正数，当前值=%.2f，使用默认值 1.0m",
                                radius_);
                    radius_ = 1.0;
                }
            } catch (...) {
                // 捕获所有转换异常（如输入 "abc" 或空行）
                RCLCPP_WARN(this->get_logger(),
                            "输入解析失败（\"%s\"），使用默认半径 1.0m",
                            input.c_str());
                radius_ = 1.0;
            }
        } else {
            // 参数已指定，直接使用
            radius_ = radius_param;
        }

        // ====================================================================
        // ③ 创建 ROS2 通信接口（发布器 + 订阅器 + 定时器）
        // ====================================================================

        // 发布器 1：向 /cmd_vel 发送速度指令
        //   消息类型 geometry_msgs/msg/Twist ，含 6 维速度分量：
        //     linear.{x, y, z}    线速度（地面机器人只用 x，前后）
        //     angular.{x, y, z}   角速度（地面机器人只用 z，偏航）
        //   队列深度 10：正常 50Hz 控制下绰绰有余。
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // 发布器 2：向 /trajectory 发送历史轨迹
        //   消息类型 nav_msgs/msg/Path，保存每帧位姿的时间序列，
        //   在 RViz2 中添加 Path Display 即可看到机器人走过的轨迹形状。
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        // 订阅器：接收 /odom 里程计数据
        //   回调函数 odom_callback 使用 std::bind 绑定到 this 指针，
        //   std::placeholders::_1 对应回调参数的第 1 个实参（Odometry::SharedPtr）。
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawCircle::odom_callback, this, std::placeholders::_1));

        // 定时器：50Hz（20ms 周期）主控制循环
        //   · 为什么不是 10Hz：圆周运动对控制平滑度敏感，50Hz 让 ω 指令变化更平缓，
        //     从而减小超调，有助于把径向误差控制在 5% 以内。
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DrawCircle::control_loop, this));

        // ====================================================================
        // ④ 初始化状态机变量
        // ====================================================================
        state_ = "IDLE";                  // 初始：空闲等待里程计
        center_x_ = 0.0;                  // 圆心 X，首次收到里程计时赋值
        center_y_ = 0.0;                  // 圆心 Y，首次收到里程计时赋值
        move_start_x_ = 0.0;              // 阶段 1 直线起点 X
        move_start_y_ = 0.0;              // 阶段 1 直线起点 Y
        current_x_ = 0.0;                 // 当前位置 X（里程计更新）
        current_y_ = 0.0;                 // 当前位置 Y（里程计更新）
        current_yaw_ = 0.0;               // 当前航向（弧度，里程计更新）
        odom_received_ = false;           // 是否已收到过里程计
        accumulated_angle_ = 0.0;         // 画圆阶段累计极角变化（弧度）
        last_polar_angle_ = 0.0;          // 上一帧极角（用于计算增量）
        has_last_polar_angle_ = false;    // 是否已有上一帧极角（用于跳变处理）
        max_radial_error_ = 0.0;          // 画圆过程中最大径向误差绝对值（统计用）
        final_distance_to_center_ = 0.0;  // 完成时距圆心距离（统计用）
        log_counter_ = 0;                 // 日志帧计数器（每 50 帧 ≈ 1s 打印一次）
        integral_error_ = 0.0;            // 积分项累积值（消除稳态误差用）
        last_yaw_error_ = 0.0;            // 上一帧航向误差（微分项 D 用）

        // 5% 径向误差阈值（米），用于完成后自动判断是否合格
        error_threshold_ = 0.05 * radius_;

        // ====================================================================
        // ⑤ 打印初始化摘要
        // ====================================================================
        RCLCPP_INFO(this->get_logger(),
                    "初始化完成：半径=%.2fm, 线速度=%.2fm/s, 减速度=%.2fm/s²",
                    radius_, linear_speed_, a_decel_);
        RCLCPP_INFO(this->get_logger(),
                    "PID: kp=%.2f ki=%.2f kd=%.2f 积分上限=%.2f",
                    kp_, k_i_, kd_, integral_max_);
        RCLCPP_INFO(this->get_logger(), "允许径向误差: %.4fm (5%%)", error_threshold_);
        RCLCPP_INFO(this->get_logger(), "等待里程计数据...");
    }

private:
    /**
     * @brief 从四元数（ROS 规范：x, y, z, w）提取 Z 轴航向角 yaw
     * @param q 里程计 pose.pose.orientation 四元数
     * @return 航向角（弧度），范围 [-π, π]
     *
     * 使用公式：
     *    yaw = atan2( 2(w·z + x·y), 1 - 2(y² + z²) )
     *
     * 说明：
     *   · 这是导航领域"欧拉角 ZYX（yaw-pitch-roll）"约定中提取 yaw 的标准公式，
     *     也称为 Tait-Bryan 角的第 3 次旋转（绕 Z 轴）。
     *   · 机器人在水平地面运动时，pitch/roll ≈ 0，使用该公式即可得到
     *     与里程计插件一致的航向角（误差 < 1° 级）。
     */
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
    {
        // sin(yaw)·cos(pitch)，当 pitch≈0 时近似等于 sin(yaw)
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        // cos(yaw)·cos(pitch)，当 pitch≈0 时近似等于 cos(yaw)
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        // atan2(y, x) 正确处理所有四个象限，返回值 [-π, π]
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief 角度归一化到主值区间 [-π, π]
     * @param angle 任意实数角度（弧度）
     * @return 等价角度，取值范围 (-π, π]
     *
     * 用途：
     *   航向误差、极角增量等可能超过 ±π，直接比较会出错。
     *   例如：370° 等价于 10°，归一化后取 10° 参与控制；
     *   -400° 等价于 -40°，归一化后取 -40°。
     *
     * 说明：
     *   使用 while 循环而非 % 取模，因为浮点取模在负数上有歧义。
     *   对实际值（一般只超出 ±π 几倍）循环次数 ≤ 2，性能开销可忽略。
     */
    double normalize_angle(double angle)
    {
        while (angle >  M_PI) angle -= 2.0 * M_PI;   // 超上界：减 2π
        while (angle < -M_PI) angle += 2.0 * M_PI;   // 超下界：加 2π
        return angle;
    }

    /**
     * @brief /odom 里程计回调：每帧新里程计数据到达时调用
     * @param msg 里程计消息共享指针，含时间戳、坐标系、位置+姿态+速度
     *
     * 处理流程：
     *   ① 从 msg.pose.pose.position 提取 x, y
     *   ② 从 msg.pose.pose.orientation 四元数提取 yaw
     *   ③ 把当前位姿追加到 path_msg_，并发布 /trajectory（RViz2 可视化）
     *   ④ 首次收到时：记录起点为圆心，切换状态启动阶段 1 直线运动
     */
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // ①② 提取当前位置与航向
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;
        current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

        // =====================================================================
        // ③ 记录并发布轨迹（RViz2 可视化）
        // =====================================================================
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = msg->header;        // 复用 odom 的 stamp 与 frame_id
        pose_stamped.pose   = msg->pose.pose;     // 直接复制完整位姿（位置+方向）

        path_msg_.header = msg->header;           // 更新路径消息头（时间、坐标系）
        path_msg_.poses.push_back(pose_stamped);  // 追加当前位姿到轨迹列表

        // 发布轨迹（即使机器人不动也发，保持 RViz2 画面刷新）
        path_pub_->publish(path_msg_);

        // =====================================================================
        // ④ 首次收到里程计：初始化圆心并启动阶段 1
        // =====================================================================
        if (!odom_received_) {
            odom_received_ = true;
            // 圆心 = 机器人启动时的初始位置
            center_x_ = current_x_;
            center_y_ = current_y_;
            RCLCPP_INFO(this->get_logger(),
                        "收到里程计数据，圆心（起点）位置: (%.3f, %.3f)",
                        center_x_, center_y_);
            // 切换到阶段 1：直线前进到圆周
            start_move_to_circle();
        }
    }

    /**
     * @brief 阶段 1 启动函数：从圆心直线前进到圆周
     *
     * 做三件事：
     *   · 切换状态机到 "MOVE_TO_CIRCLE"
     *   · 把当前位置（=圆心）保存为直线段起点，后续 control_loop
     *     用 hypot(dx, dy) 计算已走距离，判断是否走够 R 米。
     *   · 打印日志：明确进入阶段 1，便于用户观察进度。
     */
    void start_move_to_circle()
    {
        state_ = "MOVE_TO_CIRCLE";
        move_start_x_ = current_x_;
        move_start_y_ = current_y_;
        RCLCPP_INFO(this->get_logger(),
                    "=== 阶段1：从起点直线前进到圆周（距离 %.2fm）===", radius_);
    }

    /**
     * @brief TURN_AT_CIRCLE 启动函数：到达圆周后原地旋转到切向方向
     *
     * 关键背景：
     *   阶段 1（MOVE_TO_CIRCLE）机器人沿径向前进，朝向圆心外（如 +x）。
     *   但画圆需要朝向切向（如 +y，逆时针画圆时切向 = 极角 + π/2）。
     *   航向差 π/2（90°），若不先转向就直接画圆，机器人会沿径向冲出圆周。
     *
     * 本函数做三件事：
     *   · 切换状态机到 "TURN_AT_CIRCLE"
     *   · 计算目标切向航向 target_yaw = 极角 + π/2（逆时针）
     *   · 打印日志：当前航向 vs 目标航向
     */
    void start_turn_at_circle()
    {
        state_ = "TURN_AT_CIRCLE";
        // 目标航向：切向方向（逆时针画圆，切向 = 极角 + π/2）
        double dx = current_x_ - center_x_;
        double dy = current_y_ - center_y_;
        double polar_angle = std::atan2(dy, dx);
        target_yaw_ = normalize_angle(polar_angle + M_PI / 2.0);
        RCLCPP_INFO(this->get_logger(),
                    "=== TURN_AT_CIRCLE：原地旋转到切向 ===");
        RCLCPP_INFO(this->get_logger(),
                    "当前航向=%.1f° 目标航向=%.1f° 需转=%.1f°",
                    current_yaw_ * 180.0 / M_PI,
                    target_yaw_ * 180.0 / M_PI,
                    normalize_angle(target_yaw_ - current_yaw_) * 180.0 / M_PI);
    }

    /**
     * @brief 阶段 2 启动函数：TURN_AT_CIRCLE 完成后切换到圆周跟踪
     *
     * 关键变量初始化：
     *   · accumulated_angle_   清零（重新开始计数一圈角度）
     *   · last_polar_angle_    设为当前极角（下一帧才能计算增量）
     *   · has_last_polar_angle_ 置 true
     *
     * 注：由于此前已删除 TRANSITION 阶段，此处直接从 TURN_AT_CIRCLE 进入。
     *     start_draw_circle 本身不依赖前置状态，初始化逻辑保持不变。
     */
    void start_draw_circle()
    {
        state_ = "DRAW_CIRCLE";

        // 计算进入阶段 2 时刻的初始极角
        //   · 注意 atan2 的参数顺序是 (y, x)，若写反会得到错误象限
        double initial_polar = std::atan2(
            current_y_ - center_y_,
            current_x_ - center_x_);

        // 累计极角归零（重新开始计数一圈）
        //   · 此前已删除 TRANSITION 阶段，进入 DRAW_CIRCLE 前没有累计过极角
        //   · 这里直接归零，逻辑清晰
        accumulated_angle_ = 0.0;
        last_polar_angle_ = initial_polar;  // 保存"上一帧"极角的初始值
        has_last_polar_angle_ = true;

        // 打印阶段 2 入口信息，包含到达圆周起点时的实际半径（应 ≈ R）
        double r_now = std::hypot(
            current_x_ - center_x_,
            current_y_ - center_y_);
        RCLCPP_INFO(this->get_logger(), "=== 阶段2：开始绕圆心画圆 ===");
        RCLCPP_INFO(this->get_logger(),
                    "圆周起点: (%.3f, %.3f), 距圆心: %.3fm, 已累计极角: %.1f°",
                    current_x_, current_y_, r_now,
                    accumulated_angle_ * 180.0 / M_PI);
    }

    /**
     * @brief 主控制循环（50Hz，每 20ms 执行一次）
     *
     * 根据当前状态机 state_ 分支执行相应的控制逻辑：
     *
     *   MOVE_TO_CIRCLE 分支（阶段 1）：
     *     计算剩余距离 s_rem = R - distance。
     *     减速段距离 d_decel = v_max² / (2·a_decel)。
     *     s_rem > d_decel：匀速段，twist.linear.x = linear_speed_。
     *     0.01 < s_rem ≤ d_decel：平方根减速段，v = √(2·a·s_rem)。
     *     s_rem ≤ 0.01：到达圆周，停止 → 切换到 TURN_AT_CIRCLE。
     *
     *   TURN_AT_CIRCLE 分支（原地旋转到切向）：
     *     阶段 1 机器人朝向径向，画圆需朝向切向（差约 90°）。
     *     用 P 控制原地旋转：ω = k_turn · (target_yaw - current_yaw)。
     *     接近目标航向（|yaw_error| < 8.6°）时 k_turn 减半使角速度变缓，
     *     |yaw_error| < 0.57° (0.01 rad) → 切换到 DRAW_CIRCLE。
     *
     *   （已删除 TRANSITION 分支：停下转向后再启动，
     *     Gazebo 插件有充足响应时间，无需 S 曲线平滑）
     *
     *   DRAW_CIRCLE 分支（阶段 2：极坐标反馈控制绕圆心画圆，核心）：
     *     步骤 1：笛卡尔坐标 → 极坐标
     *               r = hypot(x-cx, y-cy)
     *               α = atan2(y-cy, x-cx)
     *     步骤 2：累计极角增量 Δα（用于判断何时画完一圈）
     *               Δα = normalize(α - α_last)   —— 处理 2π 跳变
     *               Δα_accumulated += Δα
     *     步骤 3：径向误差 e_r = r - R，更新最大径向误差统计
     *     步骤 4：|Δα_accumulated| ≥ 2π → 完成一圈，停止并打印误差报告
     *     步骤 5：控制律计算（前馈 + PID）
     *               yaw_desired = α + π/2 + atan2(e_r, R)
     *               Δyaw = normalize(yaw_desired - yaw_current)
     *               ω = v/R + kp·Δyaw + ki·∫e_r·dt + kd·d(Δyaw)/dt
     *               限幅 ω ∈ [-Ω_max, Ω_max]
     *     步骤 6：发布速度指令 v, ω
     *     步骤 7：每 50 帧 ≈ 1s 打印一次当前径向误差
     *
     *   DONE / IDLE 分支：
     *     保持零速度指令（防止 cmd_vel 话题被其他节点残留值影响）
     *
     * 最后统一 publish(twist)，确保每帧都有速度指令输出。
     */
    void control_loop()
    {
        // 里程计尚未到达则不输出任何指令（机器人还没 spawn 或桥接未就绪）
        if (!odom_received_) return;

        // 用于装载待发布速度指令的消息对象，每个控制帧都新建（避免残留旧值）
        geometry_msgs::msg::Twist twist;

        // ====================================================================
        // 【MOVE_TO_CIRCLE 分支】阶段 1：从圆心直线前进到圆周
        // ====================================================================
        // 平方根减速到 0（需要停下才能原地转向到切向）。
        // 到达圆周后切换到 TURN_AT_CIRCLE 原地旋转到切向方向。
        if (state_ == "MOVE_TO_CIRCLE") {
            double distance = std::hypot(current_x_ - move_start_x_,
                                         current_y_ - move_start_y_);
            double s_rem = radius_ - distance;

            // 减速段距离：从 linear_speed 平方根减速到 0 所需距离
            //   d_decel = v_max² / (2·a_decel)
            double d_decel = (linear_speed_ * linear_speed_) / (2.0 * a_decel_);

            if (s_rem > 0.01) {
                double speed;
                if (s_rem > d_decel) {
                    speed = linear_speed_;           // 匀速段
                } else {
                    // 减速段：v = √(2·a·s_rem)，s_rem→0 时 v→0
                    double v_sq = 2.0 * a_decel_ * s_rem;
                    double v_max_sq = linear_speed_ * linear_speed_;
                    if (v_sq > v_max_sq) v_sq = v_max_sq;
                    speed = std::sqrt(v_sq);
                    // 最低速度 0.05，防止卡死
                    if (speed < 0.05) speed = 0.05;
                }
                twist.linear.x = speed;
                twist.angular.z = 0.0;
            } else {
                // 到达圆周 → 停止 → 切换到 TURN_AT_CIRCLE
                twist.linear.x = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(), "到达圆周，已走 %.3fm", distance);
                start_turn_at_circle();
                return;
            }

        // ====================================================================
        // 【TURN_AT_CIRCLE 分支】新增：原地旋转到切向方向
        // ====================================================================
        // 阶段 1 机器人朝向径向（如 +x），画圆需要朝向切向（如 +y）。
        // 航向差约 90°，必须先转向，否则会沿径向冲出圆周。
        // 用 P 控制原地旋转，接近目标航向时角速度变缓（软着陆）：
        //   · |yaw_error| < 0.15 rad（约 8.6°）时 k_turn 减半，
        //     避免转向末端过冲，让机器人以更平缓的姿态切入画圆；
        //   · |yaw_error| < 0.01 rad（约 0.57°）才算转向完成，
        //     把进入 DRAW_CIRCLE 时的初始航向偏差压到最小，
        //     减小画圆初期（前 1/3 圈）的径向误差峰值。
        } else if (state_ == "TURN_AT_CIRCLE") {
            double yaw_error = normalize_angle(target_yaw_ - current_yaw_);

            if (std::abs(yaw_error) < 0.01) {  // < 0.57°
                // 转向完成 → 直接切换到 DRAW_CIRCLE
                // （已停下转向，再启动时 Gazebo 插件有充足响应时间，
                //   不需要 TRANSITION 平滑阶段，DRAW_CIRCLE 控制律自带反馈）
                twist.linear.x = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(),
                            "转向完成，当前航向=%.1f° (目标=%.1f°)",
                            current_yaw_ * 180.0 / M_PI,
                            target_yaw_ * 180.0 / M_PI);
                start_draw_circle();
                return;
            } else {
                // P 控制原地旋转
                double k_turn = 2.0;
                // 软着陆：快转到目标航向（|error| < 8.6°）时增益减半，
                // 角速度更平缓地趋向 0，避免因过冲而反复修正
                if (std::abs(yaw_error) < 0.15) {
                    k_turn = 1.0;
                }
                double omega = k_turn * yaw_error;
                // 限幅，最大 2 rad/s
                if (omega >  2.0) omega =  2.0;
                if (omega < -2.0) omega = -2.0;
                twist.linear.x = 0.0;
                twist.angular.z = omega;
            }

        // ====================================================================
        // 【DRAW_CIRCLE 分支】阶段 2：极坐标反馈控制绕圆心画圆（核心）
        // ====================================================================
        } else if (state_ == "DRAW_CIRCLE") {
            // ----------------------------------------------------------------
            // 步骤 1：笛卡尔坐标 → 极坐标
            // ----------------------------------------------------------------
            // dx/dy：机器人相对圆心的偏移向量
            double dx = current_x_ - center_x_;
            double dy = current_y_ - center_y_;
            // r：极径，机器人距圆心的实际距离（圆周跟踪目标值 = radius_）
            double r = std::hypot(dx, dy);
            // polar_angle：极角 α（弧度），从 +x 轴逆时针到 (dx, dy) 方向
            double polar_angle = std::atan2(dy, dx);

            // ----------------------------------------------------------------
            // 步骤 2：累计极角增量（用于一圈完成判断）
            // ----------------------------------------------------------------
            // 不能直接比较 polar_angle 与初始角度（因为会 2π 跳变），
            // 正确做法是每帧把"本帧 - 上一帧"归一化后累加。
            //   · normalize 保证单帧增量 ∈ [-π, π]，不会因 359°→1°
            //     这种跳变而被误判为"退了 358°"。
            if (has_last_polar_angle_) {
                double delta = normalize_angle(polar_angle - last_polar_angle_);
                accumulated_angle_ += delta;
            }
            last_polar_angle_ = polar_angle;  // 保存"上一帧极角"
            has_last_polar_angle_ = true;     // 从下一帧起开始累计增量

            // ----------------------------------------------------------------
            // 步骤 3：径向误差统计
            // ----------------------------------------------------------------
            // radial_error > 0 表示机器人在圆外（远离圆心）；< 0 表示在圆内
            double radial_error = r - radius_;
            // 记录全流程最大 |径向误差|，用于结束时与 5% 阈值比较
            double abs_radial_error = std::abs(radial_error);
            if (abs_radial_error > max_radial_error_) {
                max_radial_error_ = abs_radial_error;
            }

            // 积分项累积：integral += e_r · dt
            //   · dt = 0.02s（50Hz 控制周期）
            //   · 饱和限制：|integral| ≤ integral_max_，防止启动时累积过大
            //     （积分饱和 windup 会导致回归圆周后过冲）
            integral_error_ += radial_error * 0.02;
            if (integral_error_ >  integral_max_) integral_error_ =  integral_max_;
            if (integral_error_ < -integral_max_) integral_error_ = -integral_max_;

            // ----------------------------------------------------------------
            // 步骤 4：完成判断 —— 累计极角 ≥ 2π（一整圈）
            // ----------------------------------------------------------------
            // 用 std::abs 兼容顺时针/逆时针两种方向（虽然本控制器只逆时针）
            if (std::abs(accumulated_angle_) >= 2.0 * M_PI) {
                // 先立即发停止指令，保证机器人立刻停下
                twist.linear.x = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                final_distance_to_center_ = r;  // 保存终点距圆心距离

                // 打印误差报告摘要
                RCLCPP_INFO(this->get_logger(), "画圆完成！");
                RCLCPP_INFO(this->get_logger(), "累计极角: %.3f rad (%.1f°)",
                            accumulated_angle_,
                            accumulated_angle_ * 180.0 / M_PI);
                RCLCPP_INFO(this->get_logger(),
                            "最大径向误差: %.4fm (%.2f%%)",
                            max_radial_error_,
                            max_radial_error_ / radius_ * 100.0);
                RCLCPP_INFO(this->get_logger(),
                            "终点距圆心: %.3fm (目标 %.3fm, 误差 %.2f%%)",
                            r, radius_,
                            std::abs(r - radius_) / radius_ * 100.0);

                // 自动判断是否在 5% 误差容限内
                if (max_radial_error_ <= error_threshold_) {
                    RCLCPP_INFO(this->get_logger(),
                                "✓ 最大径向误差 %.2f%% 在 5%% 以内，符合要求",
                                max_radial_error_ / radius_ * 100.0);
                } else {
                    RCLCPP_WARN(this->get_logger(),
                                "✗ 最大径向误差 %.2f%% 超过 5%%，建议调参："
                                "降低 linear_speed 或增大 kp",
                                max_radial_error_ / radius_ * 100.0);
                }

                state_ = "DONE";
                return;  // 本帧已 publish 停止指令
            }

            // ----------------------------------------------------------------
            // 步骤 5：圆周跟踪控制律（极坐标负反馈）
            // ----------------------------------------------------------------
            // 5a. 理想切向航向：α + π/2（逆时针沿圆周切线方向）
            //     · 例如 α=0（机器人在 +x 轴上），切向为 π/2（朝 +y）✓
            //     · 例如 α=π/2（机器人在 +y 轴上），切向为 π（朝 -x）✓
            double desired_yaw = polar_angle + M_PI / 2.0;

            // 5b. 径向修正角 β = atan2(e_r, R)
            //     · e_r > 0（圆外）→ β > 0 → desired_yaw += β 偏向圆心
            //     · e_r < 0（圆内）→ β < 0 → desired_yaw += β 偏向外侧
            //     · 为什么用 atan2(e_r, R) 而不是线性 e_r/R：
            //         当 e_r 很大（比如偏差 > R）时，atan2 饱和在 ±π/2，
            //         修正角不会无限制增大，避免因大幅偏转导致小车"原地猛转"
            //         而触发驱动插件饱和。小偏差时两者近似相等（tan θ ≈ θ）。
            double beta = std::atan2(radial_error, radius_);
            desired_yaw += beta;

            // 5c. 航向误差 = 期望航向 − 当前航向，并归一化到 [-π, π]
            //     · 比如期望 3π/4、当前 -3π/4，未归一化差值 = 3π/2，
            //       会被误判为"需要右转 270°"，而归一化后 = -π/2，
            //       即"左转 90°"，符合最短路径原则
            double yaw_error = normalize_angle(desired_yaw - current_yaw_);

            // 5d. 角速度指令：前馈 + PID（P、I、D 三环）
            //     · v/R：前馈项，理想匀速圆周所需角速度（若机器人已经
            //       完全走在理想圆上，仅有这一项即可，不需要反馈）
            //     · kp * yaw_error：航向误差比例项（P 项）
            //       越大 → 修正越灵敏，但过大会使航向出现振荡
            //     · ki * integral_error_：径向误差积分项（I 项）
            //       累积历史 e_r，消除 P 项无法打破的稳态平衡
            //       （Gazebo 插件对角速度的稳态衰减由积分项补偿）
            //     · kd * d(yaw_error)/dt：航向误差微分项（D 项）
            //       按误差变化率提前阻尼，抑制 P 项超调引起的振荡；
            //       用 (yaw_error - last_yaw_error_) / dt 近似导数，
            //       dt = 0.02s（50Hz 控制周期）
            double yaw_error_derivative = (yaw_error - last_yaw_error_) / 0.02;
            last_yaw_error_ = yaw_error;
            double omega = linear_speed_ / radius_
                         + kp_ * yaw_error
                         + k_i_ * integral_error_
                         + kd_ * yaw_error_derivative;

            // 5e. 角速度限幅（软件端安全钳制）
            //     · Ω_max 取 "3 倍理想角速度" 与 "3 rad/s" 两者的较大值，
            //       半径较小时（v/R 本身大）保证有足够修正能力；
            //       半径很大时（v/R 很小）取 3 rad/s 作为兜底，修正不会太慢。
            double omega_max = std::max(3.0 * linear_speed_ / radius_, 3.0);
            if (omega >  omega_max) omega =  omega_max;
            if (omega < -omega_max) omega = -omega_max;

            // 5f. 装载指令：保持恒定线速度 + 计算出的角速度
            twist.linear.x = linear_speed_;
            twist.angular.z = omega;

            // ----------------------------------------------------------------
            // 步骤 6：周期性日志（每 50 帧 ≈ 1 秒打印一次）
            // ----------------------------------------------------------------
            // 用户可从终端实时观察：当前 r 是否≈R、径向误差百分比、
            // 当前累计角度（%）是否在稳定增长、积分项是否在累积。
            // 若 r 单调增大、误差百分比递增 → 控制失稳（通常是符号反了）
            if (++log_counter_ % 50 == 0) {
                RCLCPP_INFO(this->get_logger(),
                            "[画圆中] r=%.3fm R=%.3fm "
                            "径向误差=%.4fm (%.2f%%) "
                            "累计极角=%.1f° 积分=%.3f",
                            r, radius_,
                            radial_error,
                            radial_error / radius_ * 100.0,
                            accumulated_angle_ * 180.0 / M_PI,
                            integral_error_);
            }

        // ====================================================================
        // 【DONE 分支】画圆完成 → 保持零速度
        // ====================================================================
        // 不 return，保持每帧都 publish 零速度，防止 cmd_vel 话题
        // 被上一个指令（比如圆周运动的 ω）残留影响
        } else if (state_ == "DONE") {
            twist.linear.x = 0.0;
            twist.angular.z = 0.0;

        // ====================================================================
        // 【IDLE 分支】等待里程计 → 零速度
        // ====================================================================
        } else if (state_ == "IDLE") {
            twist.linear.x = 0.0;
            twist.angular.z = 0.0;
        }

        // ====================================================================
        // 统一出口：发布速度指令到 /cmd_vel
        // ====================================================================
        // 除了"停止后切换阶段"两处提前 return 外，所有分支都会走到这里
        cmd_vel_pub_->publish(twist);
    }

private:
    // ========================================================================
    // ROS2 通信接口成员
    // ========================================================================

    /// 速度指令发布器：向 /cmd_vel 话题发布 geometry_msgs/Twist
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    /// 轨迹路径发布器：向 /trajectory 发布 nav_msgs/Path（RViz2 可视化）
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    /// 里程计订阅器：从 /odom 接收 nav_msgs/Odometry（机器人位姿估计）
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    /// 主控制循环定时器：20ms 周期 → 50Hz
    rclcpp::TimerBase::SharedPtr timer_;

    /// 累积轨迹消息（每帧追加一个位姿点）
    nav_msgs::msg::Path path_msg_;

    // ========================================================================
    // 运动学 / 误差参数（从参数服务器或交互输入获得）
    // ========================================================================

    /// 目标圆半径（米）
    double radius_;

    /// 前进线速度（m/s），阶段 1 接近圆周时会临时减速
    double linear_speed_;

    /// 5% 径向误差阈值（米）= 0.05 * radius_，用于结束时判断合格性
    double error_threshold_;

    // ========================================================================
    // 阶段 1 减速参数
    // ========================================================================

    /// 阶段 1 减速度（m/s²），用于平方根减速到 0
    double a_decel_;

    /// 比例增益 kp，作用于航向误差 Δyaw（原 k_yaw = 4.0，保持不变）
    double kp_;

    /// 积分增益 k_i，累积径向误差消除稳态偏差
    double k_i_;

    /// 微分增益 kd，作用于航向误差变化率，抑制超调振荡
    double kd_;

    /// 上一帧航向误差（弧度），由 DRAW_CIRCLE 分支保存，微分项 D 用
    double last_yaw_error_;

    /// 积分项饱和上限（rad/s），防止积分 windup
    double integral_max_;

    /// 积分项累积值，由 DRAW_CIRCLE 分支每帧累加 e_r·dt
    double integral_error_;

    /// TURN_AT_CIRCLE 阶段的目标航向（切向方向，弧度）
    double target_yaw_;

    // ========================================================================
    // 状态机核心变量
    // ========================================================================

    /// 当前状态字符串："IDLE" / "MOVE_TO_CIRCLE" / "DRAW_CIRCLE" / "DONE"
    std::string state_;

    /// 圆心 X 坐标（= 机器人启动时的初始位置）
    double center_x_;
    /// 圆心 Y 坐标
    double center_y_;

    /// 阶段 1（MOVE_TO_CIRCLE）起点 X
    double move_start_x_;
    /// 阶段 1（MOVE_TO_CIRCLE）起点 Y
    double move_start_y_;

    /// 机器人当前 X 坐标（由 odom_callback 更新）
    double current_x_;
    /// 机器人当前 Y 坐标
    double current_y_;
    /// 机器人当前航向（弧度，由 odom_callback 四元数换算）
    double current_yaw_;

    /// 是否已收到过至少一帧里程计（为 false 时控制循环不输出）
    bool odom_received_;

    // ========================================================================
    // 画圆阶段（DRAW_CIRCLE）专用变量
    // ========================================================================

    /// 累计极角变化（弧度），|累计| ≥ 2π 即完成一圈
    double accumulated_angle_;

    /// 上一帧极角 α_last，用于计算单帧增量 Δα
    double last_polar_angle_;

    /// 是否有上一帧极角（第一帧进入阶段 2 时无法计算增量）
    bool has_last_polar_angle_;

    /// 画圆过程中最大 |径向误差|（用于最终合格性判定）
    double max_radial_error_;

    /// 结束时距圆心的最终距离（仅统计用）
    double final_distance_to_center_;

    /// 日志帧计数器，每 50 帧 = 约 1 秒打印一次当前径向误差
    int log_counter_;

public:
    /**
     * @brief 停止机器人运动（程序退出前的安全调用）
     *
     * 即使 state_ 已经是 DONE，仍需再发一次零速度，因为：
     *   · spin 退出时 control_loop 可能不在最后一帧（回调中断）
     *   · 防止 cmd_vel 话题保留最后一个非零 ω 指令使机器人缓缓漂移
     */
    void stop()
    {
        geometry_msgs::msg::Twist stop_twist;
        stop_twist.linear.x  = 0.0;
        stop_twist.angular.z = 0.0;
        cmd_vel_pub_->publish(stop_twist);
    }
};

/**
 * @brief ROS2 节点主函数入口
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组（可包含 --ros-args 后的 ROS 特定参数）
 * @return 程序退出码，0 = 正常
 *
 * 执行流程：
 *   ① rclcpp::init(argc, argv)
 *       初始化 ROS2 客户端库：加载 DDS 中间件、创建全局上下文。
 *   ② auto node = std::make_shared<DrawCircle>()
 *       创建 DrawCircle 节点共享指针（构造函数中完成参数、发布/订阅、定时器初始化）。
 *   ③ try { rclcpp::spin(node); } catch (...) {}
 *       进入事件循环：阻塞等待并分发所有回调（odom_callback、定时器的 control_loop 等），
 *       直到 rclcpp::shutdown() 被调用（如收到 SIGINT 即 Ctrl+C）。
 *       用 try/catch 兜底：防止 spin 内部异常导致资源清理被跳过。
 *   ④ node->stop()
 *       退出前主动下发停止指令（防止因中断信号到来时控制循环未在最后一帧
 *       导致 cmd_vel 残留非零，小车继续滑行）。
 *   ⑤ rclcpp::shutdown()
 *       清理 DDS、节点句柄等 ROS2 资源。
 */
int main(int argc, char** argv)
{
    // ① 初始化 ROS2 客户端库
    rclcpp::init(argc, argv);

    // ② 创建 DrawCircle 节点实例
    auto node = std::make_shared<DrawCircle>();

    // ③ 进入事件循环（阻塞）
    try {
        rclcpp::spin(node);
    } catch (...) {
        // 捕获一切异常（比如 spin 中因 RMW 层错误抛的异常），
        // 保证后续 stop() 与 shutdown() 一定会被执行
    }

    // ④ 退出前下发停止指令（安全保障）
    node->stop();

    // ⑤ 关闭 ROS2 客户端库，释放资源
    rclcpp::shutdown();
    return 0;
}