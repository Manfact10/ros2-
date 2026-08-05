/**
 * @file draw_triangle.cpp
 * @brief 麦克纳姆轮机器人走等腰三角形（顶角120°，从顶点出发，左转逆时针）
 *
 * ============================================================================
 * 功能概述
 * ============================================================================
 * 输入一个数字作为"腰长"（等腰三角形的两条等边长度），机器人从三角形顶点
 * （120°角）出发，沿三条边走完一个等腰三角形后回到起点并恢复初始航向。
 *
 * 三角形几何（顶角=120°）：
 *   · 顶角（apex）        = 120°
 *   · 两个底角            = (180° - 120°) / 2 = 30°
 *   · 两腰长度            = L          （用户输入）
 *   · 底边长度            = L · √3     （由余弦定理推得）
 *
 * 走法（逆时针 / 左转，从顶点出发）：
 *   第 1 段：前进 L        （腰）        →  到达底边顶点 1
 *   第 1 转：左转 150°     （外角=180°-30°）
 *   第 2 段：前进 L·√3     （底边）      →  到达底边顶点 2
 *   第 2 转：左转 150°
 *   第 3 段：前进 L        （腰）        →  回到顶点
 *   第 3 转：左转 60°      （外角=180°-120°，恢复初始航向）
 *
 *   外角之和 = 150° + 150° + 60° = 360° ✓（任意简单多边形外角和恒为360°）
 *
 * 坐标验证（顶点在原点，初始朝向 +x）：
 *   顶点      = (0, 0)
 *   底顶点1   = (L, 0)                      走 L 沿 +x
 *   底顶点2   = (-L/2, L·√3/2)              走 L·√3 沿 150° 方向
 *   回到顶点  = (0, 0)                       走 L 沿 300° 方向
 *   最终航向  = 0° + 150° + 150° + 60° = 360° = 0° ✓
 *
 * ============================================================================
 * 关键技术点
 * ============================================================================
 *   1. 距离跟踪：将世界坐标位移投影到当前段起点处的机体 +x 方向，
 *      得到已走距离 dist = dx·cosθ + dy·sinθ。对微小航向漂移更鲁棒，
 *      且无论机器人初始朝向如何都正确。
 *
 *   2. 直线末端减速：采用平方根减速 v = √(2·a·s_rem)，
 *      即"利用加速度减速"——恒定减速度 a 下，速度随剩余距离平方根衰减，
 *      到点时速度自然降为 0，避免高速惯性冲过目标。
 *
 *   3. 旋转末端减速：同样采用平方根减速 ω = √(2·α·θ_rem)，
 *      角速度随剩余角度平方根衰减，快转到目标角时角速度自动减小，
 *      避免旋转超调。设最低角速度 ω_min 防止卡死。
 *
 *   4. 50Hz 控制频率：减少速度指令离散化带来的超调（参考项目经验）。
 *
 *   5. 轨迹发布：每帧将当前位姿追加到 nav_msgs/Path 并发布到 /trajectory，
 *      RViz2 中添加 Path Display 即可看到三角形轨迹。
 *
 * ============================================================================
 * 使用方法
 * ============================================================================
 *   交互式输入腰长：
 *     ros2 run bme_gazebo_basics draw_triangle_cpp
 *
 *   通过参数指定腰长和速度（推荐）：
 *     ros2 run bme_gazebo_basics draw_triangle_cpp \
 *       --ros-args -p leg_length:=2.0 -p linear_speed:=0.5
 */

#include <rclcpp/rclcpp.hpp>              // ROS2 C++ 核心库（节点、日志、参数、定时器等）
#include <geometry_msgs/msg/twist.hpp>    // 速度指令消息（linear 线速度 + angular 角速度）
#include <geometry_msgs/msg/pose_stamped.hpp>  // 带时间戳+坐标系的位姿（用于轨迹消息元素）
#include <nav_msgs/msg/odometry.hpp>      // 里程计消息（位置+姿态+速度估计）
#include <nav_msgs/msg/path.hpp>          // 轨迹路径消息（一连串 PoseStamped，RViz2 可视化）
#include <cmath>                          // 数学函数：sin/cos/atan2/hypot/M_PI 等
#include <iostream>                       // 标准输入输出（交互式输入腰长）
#include <string>                         // std::string（处理输入字符串）
#include <vector>                         // std::vector（存放各段长度与转向角）

/**
 * @class DrawTriangle
 * @brief 麦克纳姆轮走等腰三角形（顶角120°）控制器
 *
 * 状态机流程：
 *
 *   ┌────────┐  收到首帧里程计  ┌──────────────────────────────┐
 *   │  IDLE  │ ──────────────▶ │  MOVE（前进当前段）           │
 *   └────────┘                  └──────────────┬───────────────┘
 *                                                │ 走够当前段长度
 *                                                ▼
 *                                          ┌──────────────┐
 *                                          │  TURN（左转） │
 *                                          └──────┬───────┘
 *                                                 │ 转够当前段外角
 *                                                 ▼
 *                                     还有下一段？─┬─ 是：MOVE 下一段
 *                                                 └─ 否：DONE
 *
 * 三段长度与三次转向通过 segment_lengths_ / turn_angles_ 数组描述：
 *   segment_lengths_ = { L, L·√3, L }
 *   turn_angles_     = { 150°, 150°, 60° }  （左转，弧度）
 */
class DrawTriangle : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数：创建节点 "draw_triangle" 并完成全部初始化
     *
     * 执行顺序：
     *   ① 声明并读取 ROS2 参数（leg_length、linear_speed、a_decel、angular_speed、angular_decel）
     *   ② 若 leg_length ≤ 0，则通过 stdin 交互式输入腰长
     *   ③ 根据腰长计算三段长度 segment_lengths_ 与三次转向角 turn_angles_
     *   ④ 创建 /cmd_vel、/trajectory 两个发布器
     *   ⑤ 创建 /odom 订阅器，回调中更新位姿、发布轨迹、触发启动
     *   ⑥ 创建 50Hz 定时器，周期性调用 control_loop()
     *   ⑦ 初始化所有状态机变量，打印参数摘要
     */
    DrawTriangle() : Node("draw_triangle")
    {
        // ====================================================================
        // ① 声明并读取 ROS2 参数
        // ====================================================================
        // leg_length ：等腰三角形腰长（米），默认 -1.0 表示需要交互式输入
        this->declare_parameter("leg_length", -1.0);

        // linear_speed ：三段直线共用的线速度大小（m/s）
        //   · 默认 0.5 m/s，三角形有 150° 大角度转向，速度适中便于精确停点
        this->declare_parameter("linear_speed", 0.9);

        // a_decel ：每段直线末端的减速度（m/s²），用于平方根减速到 0
        //   · 1.5 m/s² 是麦克纳姆轮中等保守值，不打滑
        this->declare_parameter("a_decel", 1.5);

        // angular_speed ：旋转时的最大角速度（rad/s）
        //   · 1.0 rad/s（约 57°/s），150° 转向约需 3 秒，平稳不打滑
        this->declare_parameter("angular_speed", 1.0);

        // angular_decel ：旋转末端的角减速度（rad/s²），用于平方根减速到 0
        //   · 2.0 rad/s²，配合 1.0 rad/s 时减速段角度 = ω²/(2α) = 0.25 rad ≈ 14°
        this->declare_parameter("angular_decel", 2.0);

        // 读取参数实际值
        double leg_param    = this->get_parameter("leg_length").as_double();
        linear_speed_       = this->get_parameter("linear_speed").as_double();
        a_decel_            = this->get_parameter("a_decel").as_double();
        angular_speed_      = this->get_parameter("angular_speed").as_double();
        angular_decel_      = this->get_parameter("angular_decel").as_double();

        // ====================================================================
        // ② 交互式输入腰长（当参数未指定时）
        // ====================================================================
        if (leg_param <= 0) {
            std::cout << "请输入等腰三角形的腰长（米）: ";
            std::string input;
            std::getline(std::cin, input);
            try {
                leg_length_ = std::stod(input);
                if (leg_length_ <= 0) {
                    RCLCPP_WARN(this->get_logger(),
                                "输入腰长必须为正数，当前值=%.2f，使用默认值 1.0m",
                                leg_length_);
                    leg_length_ = 1.0;
                }
            } catch (...) {
                RCLCPP_WARN(this->get_logger(),
                            "输入解析失败（\"%s\"），使用默认腰长 1.0m",
                            input.c_str());
                leg_length_ = 1.0;
            }
        } else {
            leg_length_ = leg_param;
        }

        // ====================================================================
        // ③ 根据腰长计算三段长度与三次转向角
        // ====================================================================
        // 三段长度：腰 L、底边 L·√3、腰 L
        //   底边由余弦定理：base² = L² + L² - 2·L·L·cos(120°) = 2L² + L² = 3L²
        //   → base = L·√3
        double base_length = leg_length_ * std::sqrt(3.0);
        segment_lengths_.resize(3);
        segment_lengths_[0] = leg_length_;            // 第 1 段：腰
        segment_lengths_[1] = base_length;            // 第 2 段：底边
        segment_lengths_[2] = leg_length_;            // 第 3 段：腰

        // 三次转向角（左转，正值为逆时针）：
        //   外角 = 180° - 内角
        //   底角处（内角 30°）：左转 150°
        //   顶角处（内角 120°）：左转 60°
        turn_angles_.resize(3);
        turn_angles_[0] = 150.0 * M_PI / 180.0;       // 第 1 段后：底顶点 1，左转 150°
        turn_angles_[1] = 150.0 * M_PI / 180.0;       // 第 2 段后：底顶点 2，左转 150°
        turn_angles_[2] = 60.0  * M_PI / 180.0;       // 第 3 段后：回到顶点，左转 60°

        // ====================================================================
        // ④ 创建 ROS2 通信接口（发布器 + 订阅器 + 定时器）
        // ====================================================================

        // 发布器 1：向 /cmd_vel 发送速度指令
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // 发布器 2：向 /trajectory 发送历史轨迹（RViz2 Path Display 可视化）
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        // 订阅器：接收 /odom 里程计数据
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawTriangle::odom_callback, this, std::placeholders::_1));

        // 定时器：50Hz（20ms 周期）主控制循环
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DrawTriangle::control_loop, this));

        // ====================================================================
        // ⑤ 初始化状态机变量
        // ====================================================================
        state_ = "IDLE";          // 初始：空闲等待里程计
        segment_index_ = 0;       // 当前段索引（0~2）
        start_x_ = 0.0;           // 当前段起点 X（世界坐标）
        start_y_ = 0.0;           // 当前段起点 Y（世界坐标）
        start_yaw_ = 0.0;         // 当前段起点航向（用于计算投影方向）
        apex_x_ = 0.0;            // 三角形顶点 X（第 1 段起点）
        apex_y_ = 0.0;            // 三角形顶点 Y
        turn_start_yaw_ = 0.0;    // 当前旋转起点航向（用于计算已转角度）
        current_x_ = 0.0;         // 机器人当前 X（里程计更新）
        current_y_ = 0.0;         // 机器人当前 Y（里程计更新）
        current_yaw_ = 0.0;       // 机器人当前航向（弧度）
        odom_received_ = false;   // 是否已收到过里程计
        log_counter_ = 0;         // 日志帧计数器

        // 打印初始化摘要
        RCLCPP_INFO(this->get_logger(),
                    "初始化完成：腰长=%.2fm, 底边=%.2fm, 线速度=%.2fm/s, 角速度=%.2frad/s",
                    leg_length_, base_length, linear_speed_, angular_speed_);
        RCLCPP_INFO(this->get_logger(),
                    "运动方式：顶点出发→左转150°→左转150°→左转60°（逆时针）");
        RCLCPP_INFO(this->get_logger(), "等待里程计数据...");
    }

private:
    /**
     * @brief 从四元数提取 Z 轴航向角 yaw
     * @param q 里程计 pose.pose.orientation 四元数
     * @return 航向角（弧度），范围 [-π, π]
     *
     * 使用 ZYX 欧拉角约定中提取 yaw 的标准公式：
     *    yaw = atan2( 2(w·z + x·y), 1 - 2(y² + z²) )
     */
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
    {
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief 将角度归一化到 [-π, π] 范围
     * @param angle 输入角度（弧度）
     * @return 归一化后的角度
     *
     * 作用：处理角度环绕问题，例如 370° 归一化为 10°，-400° 归一化为 -40°。
     * 用于计算"已转角度"时避免 ±π 跳变造成的误判。
     */
    double normalize_angle(double angle)
    {
        while (angle >  M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    /**
     * @brief /odom 里程计回调：每帧新里程计数据到达时调用
     *
     * 处理流程：
     *   ① 从 msg.pose.pose.position 提取 x, y
     *   ② 从 msg.pose.pose.orientation 四元数提取 yaw
     *   ③ 把当前位姿追加到 path_msg_，并发布 /trajectory（RViz2 可视化）
     *   ④ 首次收到时：切换状态启动第 1 段直线运动
     */
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // ①② 提取当前位置与航向
        current_x_   = msg->pose.pose.position.x;
        current_y_   = msg->pose.pose.position.y;
        current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

        // ③ 记录并发布轨迹（RViz2 可视化）
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = msg->header;      // 复用 odom 的 stamp 与 frame_id
        pose_stamped.pose   = msg->pose.pose;   // 直接复制完整位姿

        path_msg_.header = msg->header;         // 更新路径消息头
        path_msg_.poses.push_back(pose_stamped); // 追加当前位姿到轨迹列表
        path_pub_->publish(path_msg_);          // 发布轨迹

        // ④ 首次收到里程计：启动第 1 段
        if (!odom_received_) {
            odom_received_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "收到里程计数据，起点位置: (%.3f, %.3f), 航向=%.1f°",
                        current_x_, current_y_, current_yaw_ * 180.0 / M_PI);
            start_next_segment();
        }
    }

    /**
     * @brief 启动下一段直线运动
     *
     * 做三件事：
     *   · 切换状态机到 "MOVE"
     *   · 把当前位置和航向保存为当前段的起点，后续 control_loop
     *     用投影距离判断是否走够 segment_lengths_[segment_index_] 米
     *   · 打印日志：明确进入第几段、长度
     */
    void start_next_segment()
    {
        state_ = "MOVE";
        start_x_   = current_x_;
        start_y_   = current_y_;
        start_yaw_ = current_yaw_;

        // 第 1 段起点即三角形顶点，记录下来用于完成后计算"回到起点偏差"
        if (segment_index_ == 0) {
            apex_x_ = current_x_;
            apex_y_ = current_y_;
        }

        const char* seg_name[3] = {"腰1", "底边", "腰2"};
        RCLCPP_INFO(this->get_logger(),
                    "=== 第 %d 段（%s）：前进 %.3fm ===",
                    segment_index_ + 1, seg_name[segment_index_],
                    segment_lengths_[segment_index_]);
    }

    /**
     * @brief 启动当前段末尾的左转
     *
     * 做三件事：
     *   · 切换状态机到 "TURN"
     *   · 把当前航向保存为旋转起点，后续用 normalize_angle(current_yaw - turn_start_yaw)
     *     计算"已转角度"
     *   · 打印日志：明确要左转多少度
     */
    void start_turn()
    {
        state_ = "TURN";
        turn_start_yaw_ = current_yaw_;
        RCLCPP_INFO(this->get_logger(),
                    "--- 第 %d 段后：左转 %.1f° ---",
                    segment_index_ + 1,
                    turn_angles_[segment_index_] * 180.0 / M_PI);
    }

    /**
     * @brief 主控制循环（50Hz，每 20ms 执行一次）
     *
     * 状态机逻辑：
     *   IDLE ：等待里程计，不发送速度指令
     *   MOVE ：直线前进，末端平方根减速，走够当前段长度后切换到 TURN
     *   TURN ：原地左转，末端平方根减速，转够当前段外角后切换到下一段 MOVE 或 DONE
     *   DONE ：三角形完成，保持零速度
     *
     * MOVE 状态内部控制：
     *   1. 已走距离 dist = dx·cos(start_yaw) + dy·sin(start_yaw)（投影到机体 +x）
     *   2. 剩余距离 s_rem = segment_length - dist
     *   3. 减速段距离 d_decel = v² / (2·a)
     *   4. s_rem > d_decel：匀速段，speed = linear_speed
     *   5. 0.01 < s_rem ≤ d_decel：平方根减速段，speed = √(2·a·s_rem)
     *   6. s_rem ≤ 0.01：该段完成 → 切换到 TURN
     *
     * TURN 状态内部控制：
     *   1. 已转角度 turned = normalize(current_yaw - turn_start_yaw)
     *   2. 剩余角度 θ_rem = turn_angle - turned
     *   3. 减速段角度 θ_decel = ω² / (2·α)
     *   4. θ_rem > θ_decel：匀速段，ω = angular_speed
     *   5. 0.01 < θ_rem ≤ θ_decel：平方根减速段，ω = √(2·α·θ_rem)
     *   6. θ_rem ≤ 0.01：该次旋转完成 → 切换到下一段 MOVE 或 DONE
     */
    void control_loop()
    {
        // 里程计尚未到达则不输出任何指令
        if (!odom_received_) return;

        geometry_msgs::msg::Twist twist;

        // ====================================================================
        // 【MOVE 状态】走当前段直线
        // ====================================================================
        if (state_ == "MOVE") {
            // 计算从段起点出发的位移
            double dx = current_x_ - start_x_;
            double dy = current_y_ - start_y_;

            // 投影到段起点处的机体 +x 方向，得到已走距离（非负）
            //   机体 x 轴在世界坐标中的方向向量 = (cosθ, sinθ)
            //   dist = dx·cosθ + dy·sinθ
            double dist = dx * std::cos(start_yaw_) + dy * std::sin(start_yaw_);

            // 剩余距离
            double s_rem = segment_lengths_[segment_index_] - dist;

            // 减速段距离：从 linear_speed 平方根减速到 0 所需距离
            //   d_decel = v_max² / (2·a_decel)
            double d_decel = (linear_speed_ * linear_speed_) / (2.0 * a_decel_);

            if (s_rem > 0.01) {
                double speed;
                if (s_rem > d_decel) {
                    // 匀速段：全速前进
                    speed = linear_speed_;
                } else {
                    // 减速段：v = √(2·a·s_rem)，s_rem→0 时 v→0（利用加速度减速）
                    double v_sq = 2.0 * a_decel_ * s_rem;
                    double v_max_sq = linear_speed_ * linear_speed_;
                    if (v_sq > v_max_sq) v_sq = v_max_sq;
                    speed = std::sqrt(v_sq);
                    // 最低速度 0.05，防止卡死
                    if (speed < 0.05) speed = 0.05;
                }
                twist.linear.x  = speed;
                twist.linear.y  = 0.0;
                twist.angular.z = 0.0;

                // 周期性日志（每 50 帧 ≈ 1 秒打印一次）
                if (++log_counter_ % 50 == 0) {
                    RCLCPP_INFO(this->get_logger(),
                                "[MOVE] 段%d 已走=%.3fm / %.3fm, 剩余=%.3fm, 速度=%.3fm/s",
                                segment_index_ + 1, dist,
                                segment_lengths_[segment_index_], s_rem, speed);
                }
            } else {
                // 该段完成 → 停止 → 切换到旋转
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(),
                            "第 %d 段完成，实际走了 %.3fm",
                            segment_index_ + 1, dist);
                start_turn();
                return;
            }

        // ====================================================================
        // 【TURN 状态】原地左转
        // ====================================================================
        } else if (state_ == "TURN") {
            // 已转角度（归一化到 [-π, π]）
            //   左转（正角速度）时该值从 0 正向增加
            //   最大转向 150° = 2.618 rad < π，不会发生 2π 跳变，安全
            double turned = normalize_angle(current_yaw_ - turn_start_yaw_);

            // 剩余角度
            double theta_rem = turn_angles_[segment_index_] - turned;

            // 减速段角度：从 angular_speed 平方根减速到 0 所需角度
            //   θ_decel = ω_max² / (2·α)
            double theta_decel = (angular_speed_ * angular_speed_) / (2.0 * angular_decel_);

            if (theta_rem > 0.01) {
                double omega;
                if (theta_rem > theta_decel) {
                    // 匀速段：全速左转
                    omega = angular_speed_;
                } else {
                    // 减速段：ω = √(2·α·θ_rem)，θ_rem→0 时 ω→0
                    //   快旋转到角时角速度自动减小，避免超调
                    double w_sq = 2.0 * angular_decel_ * theta_rem;
                    double w_max_sq = angular_speed_ * angular_speed_;
                    if (w_sq > w_max_sq) w_sq = w_max_sq;
                    omega = std::sqrt(w_sq);
                    // 最低角速度 0.1 rad/s，防止卡死
                    if (omega < 0.1) omega = 0.1;
                }
                twist.linear.x  = 0.0;
                twist.linear.y  = 0.0;
                twist.angular.z = omega;   // 正值 = 左转（逆时针）

                // 周期性日志
                if (++log_counter_ % 50 == 0) {
                    RCLCPP_INFO(this->get_logger(),
                                "[TURN] 段%d后 已转=%.1f° / %.1f°, 剩余=%.1f°, ω=%.3frad/s",
                                segment_index_ + 1,
                                turned * 180.0 / M_PI,
                                turn_angles_[segment_index_] * 180.0 / M_PI,
                                theta_rem * 180.0 / M_PI, omega);
                }
            } else {
                // 旋转完成 → 停止 → 切换到下一段或 DONE
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(),
                            "第 %d 次旋转完成，实际转 %.1f°",
                            segment_index_ + 1, turned * 180.0 / M_PI);

                segment_index_++;
                if (segment_index_ >= 3) {
                    // 三段全部走完
                    state_ = "DONE";
                    // 回到顶点（起点）的偏差，用第 1 段起点（apex）计算
                    double return_err = std::hypot(current_x_ - apex_x_,
                                                   current_y_ - apex_y_);
                    RCLCPP_INFO(this->get_logger(), "等腰三角形绘制完成！");
                    RCLCPP_INFO(this->get_logger(),
                                "当前位置: (%.3f, %.3f), 航向=%.1f°",
                                current_x_, current_y_,
                                current_yaw_ * 180.0 / M_PI);
                    RCLCPP_INFO(this->get_logger(),
                                "回到起点偏差: %.4fm", return_err);
                } else {
                    // 开始下一段直线
                    start_next_segment();
                }
                return;
            }

        // ====================================================================
        // 【DONE 状态】三角形完成 → 保持零速度
        // ====================================================================
        } else if (state_ == "DONE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = 0.0;

        // ====================================================================
        // 【IDLE 状态】等待里程计 → 零速度
        // ====================================================================
        } else if (state_ == "IDLE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = 0.0;
        }

        // 统一出口：发布速度指令到 /cmd_vel
        cmd_vel_pub_->publish(twist);
    }

private:
    // ========================================================================
    // ROS2 通信接口成员
    // ========================================================================

    /// 速度指令发布器：向 /cmd_vel 发布 geometry_msgs/Twist
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;

    /// 轨迹路径发布器：向 /trajectory 发布 nav_msgs/Path（RViz2 可视化）
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    /// 里程计订阅器：从 /odom 接收 nav_msgs/Odometry
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

    /// 主控制循环定时器：20ms 周期 → 50Hz
    rclcpp::TimerBase::SharedPtr timer_;

    /// 累积轨迹消息（每帧追加一个位姿点）
    nav_msgs::msg::Path path_msg_;

    // ========================================================================
    // 运动参数
    // ========================================================================

    /// 等腰三角形腰长（米）
    double leg_length_;

    /// 直线段线速度大小（m/s）
    double linear_speed_;

    /// 直线段末端减速度（m/s²），用于平方根减速到 0
    double a_decel_;

    /// 旋转最大角速度（rad/s）
    double angular_speed_;

    /// 旋转末端角减速度（rad/s²），用于平方根减速到 0
    double angular_decel_;

    // ========================================================================
    // 三段长度与三次转向角
    // ========================================================================

    /// 三段长度（米）：{ 腰 L, 底边 L·√3, 腰 L }
    std::vector<double> segment_lengths_;

    /// 三次左转角度（弧度）：{ 150°, 150°, 60° }
    std::vector<double> turn_angles_;

    // ========================================================================
    // 状态机变量
    // ========================================================================

    /// 当前状态："IDLE" / "MOVE" / "TURN" / "DONE"
    std::string state_;

    /// 当前段索引（0=腰1, 1=底边, 2=腰2）
    int segment_index_;

    /// 当前段起点 X 坐标（世界坐标系）
    double start_x_;
    /// 当前段起点 Y 坐标
    double start_y_;
    /// 当前段起点航向角（弧度），用于计算投影方向
    double start_yaw_;

    /// 三角形顶点（第 1 段起点）X 坐标，完成后用于计算回到起点偏差
    double apex_x_;
    /// 三角形顶点 Y 坐标
    double apex_y_;

    /// 当前旋转起点航向角（弧度），用于计算已转角度
    double turn_start_yaw_;

    /// 机器人当前 X 坐标（由 odom_callback 更新）
    double current_x_;
    /// 机器人当前 Y 坐标
    double current_y_;
    /// 机器人当前航向（弧度）
    double current_yaw_;

    /// 是否已收到过至少一帧里程计
    bool odom_received_;

    /// 日志帧计数器，每 50 帧 ≈ 1 秒打印一次
    int log_counter_;

public:
    /**
     * @brief 停止机器人运动（程序退出前的安全调用）
     *
     * 向 /cmd_vel 发送零速度指令，防止机器人因 cmd_vel 话题残留
     * 最后一个非零指令而继续滑行。
     */
    void stop()
    {
        geometry_msgs::msg::Twist stop_twist;
        stop_twist.linear.x  = 0.0;
        stop_twist.linear.y  = 0.0;
        stop_twist.angular.z = 0.0;
        cmd_vel_pub_->publish(stop_twist);
    }
};

/**
 * @brief ROS2 节点主函数入口
 *
 * 执行流程：
 *   ① rclcpp::init：初始化 ROS2 客户端库
 *   ② 创建 DrawTriangle 节点实例
 *   ③ rclcpp::spin：进入事件循环，阻塞分发回调
 *   ④ node->stop()：退出前下发停止指令（安全保障）
 *   ⑤ rclcpp::shutdown：清理 ROS2 资源
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DrawTriangle>();

    try {
        rclcpp::spin(node);
    } catch (...) {
        // 捕获异常，保证后续 stop() 与 shutdown() 被执行
    }

    node->stop();
    rclcpp::shutdown();
    return 0;
}
