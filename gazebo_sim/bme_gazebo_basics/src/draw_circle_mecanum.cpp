/**
 * @file draw_circle_mecanum.cpp
 * @brief 麦克纳姆轮机器人画圆运动控制节点（航向不变，纯平移版）
 *
 * ============================================================================
 * 功能概述
 * ============================================================================
 * 全程航向不发生改变，只使用麦克纳姆轮 linear.x + linear.y 全向移动实现画圆。
 * 使用前馈 + PID 控制律将径向误差控制在 5% 以内，控制频率 50Hz，线速度 0.9 m/s。
 *
 * 阶段 1（MOVE_TO_CIRCLE）：
 *   沿锁定航向（机体 +x）直线前进 radius 米到达圆周，末端平方根减速。
 *
 * 阶段 2（DRAW_CIRCLE）：
 *   保持航向不变，通过世界坐标系下的目标速度（切向前馈 + 径向 PID 修正）
 *   经航向旋转矩阵转换为机体 linear.x / linear.y 指令。
 *
 * ============================================================================
 * 控制律（世界坐标系 → 机体坐标系）
 * ============================================================================
 *   1. 切向前馈（世界坐标系，逆时针）：
 *        v_w_ff_x = -v · sin(α)
 *        v_w_ff_y =  v · cos(α)
 *
 *   2. 径向 PID 修正（世界坐标系，指向 / 背离圆心）：
 *        e_r = r - R
 *        PID = kp·e_r + ki·∫e_r·dt + kd·de_r/dt
 *        v_w_corr_x = -PID · cos(α)
 *        v_w_corr_y = -PID · sin(α)
 *        （e_r > 0 时产生指向圆心的速度分量）
 *
 *   3. 世界 → 机体旋转（航向 θ 固定）：
 *        v_body_x =  v_w_x·cos(θ) + v_w_y·sin(θ)
 *        v_body_y = -v_w_x·sin(θ) + v_w_y·cos(θ)
 *
 *   4. angular.z ≡ 0（航向全程不变）
 *
 * ============================================================================
 * 使用方法
 * ============================================================================
 *   交互式输入半径：
 *     ros2 run bme_gazebo_basics draw_circle_mecanum_cpp
 *
 *   通过参数指定：
 *     ros2 run bme_gazebo_basics draw_circle_mecanum_cpp \
 *       --ros-args -p radius:=2.0 -p linear_speed:=0.9
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <cmath>
#include <iostream>
#include <string>

/**
 * @class DrawCircleMecanum
 * @brief 麦克纳姆轮画圆控制器（航向不变）
 *
 * 状态机流程：
 *
 *   ┌────────┐  收到首帧里程计   ┌─────────────────┐  走够半径 R   ┌──────────────┐
 *   │  IDLE  │ ──────────────▶ │ MOVE_TO_CIRCLE  │ ───────────▶ │ DRAW_CIRCLE  │
 *   └────────┘                  └─────────────────┘               └──────┬───────┘
 *                                                                        │ 累计极角 ≥ 2π
 *                                                                        ▼
 *                                                                  ┌──────────┐
 *                                                                  │   DONE   │
 *                                                                  └──────────┘
 */
class DrawCircleMecanum : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     *
     * 执行顺序：
     *   ① 声明并读取 ROS2 参数（radius、linear_speed）
     *   ② 若 radius ≤ 0，则通过 stdin 交互式输入半径
     *   ③ 创建 /cmd_vel、/trajectory 两个发布器
     *   ④ 创建 /odom 订阅器，回调中更新位姿、发布轨迹、触发启动
     *   ⑤ 创建 50Hz 定时器，周期性调用 control_loop() 进行状态机+控制律计算
     *   ⑥ 初始化所有状态机变量，打印参数摘要
     */
    DrawCircleMecanum() : Node("draw_circle_mecanum")
    {
        // ====================================================================
        // ① 声明并读取 ROS2 参数
        // ====================================================================
        this->declare_parameter("radius", -1.0);
        this->declare_parameter("linear_speed", 0.9);

        // PID 参数
        this->declare_parameter("kp", 3.0);
        this->declare_parameter("ki", 1.0);
        this->declare_parameter("kd", 0.5);
        this->declare_parameter("integral_max", 0.5);

        // 阶段 1 减速参数
        this->declare_parameter("a_decel", 1.5);

        double radius_param = this->get_parameter("radius").as_double();
        linear_speed_ = this->get_parameter("linear_speed").as_double();
        kp_           = this->get_parameter("kp").as_double();
        ki_           = this->get_parameter("ki").as_double();
        kd_           = this->get_parameter("kd").as_double();
        integral_max_ = this->get_parameter("integral_max").as_double();
        a_decel_      = this->get_parameter("a_decel").as_double();

        // ====================================================================
        // ② 若 radius ≤ 0，则通过 stdin 交互式输入半径
        // ====================================================================
        if (radius_param <= 0) {
            std::cout << "请输入圆的半径（米）: ";
            std::string input;
            std::getline(std::cin, input);
            try {
                radius_ = std::stod(input);
                if (radius_ <= 0) {
                    RCLCPP_WARN(this->get_logger(),
                                "输入半径必须为正数，当前值=%.2f，使用默认值 1.0m",
                                radius_);
                    radius_ = 1.0;
                }
            } catch (...) {
                RCLCPP_WARN(this->get_logger(),
                            "输入解析失败（\"%s\"），使用默认半径 1.0m",
                            input.c_str());
                radius_ = 1.0;
            }
        } else {
            radius_ = radius_param;
        }

        // ====================================================================
        // ③ 创建 /cmd_vel、/trajectory 两个发布器
        // ====================================================================
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        path_pub_    = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        // ====================================================================
        // ④ 创建 /odom 订阅器
        // ====================================================================
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawCircleMecanum::odom_callback, this, std::placeholders::_1));

        // ====================================================================
        // ⑤ 创建 50Hz 定时器
        // ====================================================================
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DrawCircleMecanum::control_loop, this));

        // ====================================================================
        // ⑥ 初始化所有状态机变量
        // ====================================================================
        state_              = "IDLE";
        center_x_           = 0.0;
        center_y_           = 0.0;
        body_yaw_           = 0.0;
        move_start_x_       = 0.0;
        move_start_y_       = 0.0;
        current_x_          = 0.0;
        current_y_          = 0.0;
        current_yaw_        = 0.0;
        odom_received_      = false;
        accumulated_angle_  = 0.0;
        last_polar_angle_   = 0.0;
        has_last_polar_angle_ = false;
        max_radial_error_   = 0.0;
        integral_error_     = 0.0;
        last_radial_error_  = 0.0;
        log_counter_        = 0;
        error_threshold_    = 0.05 * radius_;

        // 打印参数摘要
        RCLCPP_INFO(this->get_logger(),
                    "初始化完成：半径=%.2fm, 线速度=%.2fm/s, 控制频率=50Hz",
                    radius_, linear_speed_);
        RCLCPP_INFO(this->get_logger(),
                    "PID: kp=%.2f ki=%.2f kd=%.2f 积分上限=%.2f",
                    kp_, ki_, kd_, integral_max_);
        RCLCPP_INFO(this->get_logger(),
                    "允许径向误差: %.4fm (5%%)", error_threshold_);
        RCLCPP_INFO(this->get_logger(),
                    "运动方式：航向不变，纯麦克纳姆轮全向平移");
        RCLCPP_INFO(this->get_logger(), "等待里程计数据...");
    }

private:
    /**
     * @brief 从四元数提取 Z 轴航向角 yaw
     */
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
    {
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief 角度归一化到 [-π, π]
     */
    double normalize_angle(double angle)
    {
        while (angle >  M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    /**
     * @brief /odom 里程计回调
     *
     * 处理流程：
     *   ① 提取当前位置 x, y 与航向 yaw
     *   ② 追加位姿到轨迹消息并发布 /trajectory
     *   ③ 首次收到时：记录圆心、锁定航向、启动阶段 1
     */
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_   = msg->pose.pose.position.x;
        current_y_   = msg->pose.pose.position.y;
        current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

        // 记录并发布轨迹（RViz2 可视化）
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = msg->header;
        pose_stamped.pose   = msg->pose.pose;
        path_msg_.header = msg->header;
        path_msg_.poses.push_back(pose_stamped);
        path_pub_->publish(path_msg_);

        // 首次收到里程计：初始化圆心并启动
        if (!odom_received_) {
            odom_received_ = true;
            center_x_ = current_x_;
            center_y_ = current_y_;
            body_yaw_ = current_yaw_;  // 锁定航向，全程不变
            RCLCPP_INFO(this->get_logger(),
                        "收到里程计数据，圆心: (%.3f, %.3f), 锁定航向=%.1f°",
                        center_x_, center_y_, body_yaw_ * 180.0 / M_PI);
            start_move_to_circle();
        }
    }

    /**
     * @brief 阶段 1 启动：从圆心直线前进到圆周
     */
    void start_move_to_circle()
    {
        state_ = "MOVE_TO_CIRCLE";
        move_start_x_ = current_x_;
        move_start_y_ = current_y_;
        RCLCPP_INFO(this->get_logger(),
                    "=== 阶段1：沿锁定航向直线前进 %.2fm 到圆周 ===", radius_);
    }

    /**
     * @brief 阶段 2 启动：开始绕圆心画圆
     */
    void start_draw_circle()
    {
        state_ = "DRAW_CIRCLE";

        double initial_polar = std::atan2(
            current_y_ - center_y_,
            current_x_ - center_x_);

        accumulated_angle_    = 0.0;
        last_polar_angle_     = initial_polar;
        has_last_polar_angle_ = true;
        integral_error_       = 0.0;
        last_radial_error_    = 0.0;

        double r_now = std::hypot(current_x_ - center_x_,
                                   current_y_ - center_y_);
        RCLCPP_INFO(this->get_logger(), "=== 阶段2：开始绕圆心画圆 ===");
        RCLCPP_INFO(this->get_logger(),
                    "圆周起点: (%.3f, %.3f), 距圆心: %.3fm, 航向保持=%.1f°",
                    current_x_, current_y_, r_now,
                    body_yaw_ * 180.0 / M_PI);
    }

    /**
     * @brief 主控制循环（50Hz）
     *
     * MOVE_TO_CIRCLE 分支：
     *   沿锁定航向直线前进，末端平方根减速。
     *
     * DRAW_CIRCLE 分支（核心）：
     *   1. 计算极坐标 (r, α)
     *   2. 累计极角增量 Δα
     *   3. PID 计算径向修正量
     *   4. 世界坐标系切向前馈 + 径向修正 → 机体坐标系 linear.x / linear.y
     *   5. |累计极角| ≥ 2π → 完成
     */
    void control_loop()
    {
        if (!odom_received_) return;

        geometry_msgs::msg::Twist twist;
        // 全程 angular.z = 0
        twist.angular.z = 0.0;

        // ====================================================================
        // 【MOVE_TO_CIRCLE】阶段 1：沿锁定航向直线前进
        // ====================================================================
        if (state_ == "MOVE_TO_CIRCLE") {
            double distance = std::hypot(current_x_ - move_start_x_,
                                         current_y_ - move_start_y_);
            double s_rem = radius_ - distance;
            double d_decel = (linear_speed_ * linear_speed_) / (2.0 * a_decel_);

            if (s_rem > 0.01) {
                double speed;
                if (s_rem > d_decel) {
                    speed = linear_speed_;
                } else {
                    double v_sq = 2.0 * a_decel_ * s_rem;
                    double v_max_sq = linear_speed_ * linear_speed_;
                    if (v_sq > v_max_sq) v_sq = v_max_sq;
                    speed = std::sqrt(v_sq);
                    if (speed < 0.05) speed = 0.05;
                }
                twist.linear.x = speed;
                twist.linear.y = 0.0;
            } else {
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(),
                            "到达圆周，已走 %.3fm", distance);
                start_draw_circle();
                return;
            }

        // ====================================================================
        // 【DRAW_CIRCLE】阶段 2：前馈+PID 绕圆心画圆
        // ====================================================================
        } else if (state_ == "DRAW_CIRCLE") {
            // ----------------------------------------------------------------
            // 步骤 1：笛卡尔 → 极坐标
            // ----------------------------------------------------------------
            double dx = current_x_ - center_x_;
            double dy = current_y_ - center_y_;
            double r = std::hypot(dx, dy);
            double polar_angle = std::atan2(dy, dx);

            // ----------------------------------------------------------------
            // 步骤 2：累计极角增量（用于一圈完成判断）
            // ----------------------------------------------------------------
            if (has_last_polar_angle_) {
                double delta = normalize_angle(polar_angle - last_polar_angle_);
                accumulated_angle_ += delta;
            }
            last_polar_angle_ = polar_angle;
            has_last_polar_angle_ = true;

            // ----------------------------------------------------------------
            // 步骤 3：径向误差统计与 PID 计算
            // ----------------------------------------------------------------
            double radial_error = r - radius_;
            double abs_error = std::abs(radial_error);
            if (abs_error > max_radial_error_) {
                max_radial_error_ = abs_error;
            }

            // P 项
            double p_term = kp_ * radial_error;

            // I 项（带积分饱和限制，防止 windup）
            integral_error_ += radial_error * 0.02;  // dt = 20ms
            if (integral_error_ >  integral_max_) integral_error_ =  integral_max_;
            if (integral_error_ < -integral_max_) integral_error_ = -integral_max_;
            double i_term = ki_ * integral_error_;

            // D 项
            double d_term = kd_ * (radial_error - last_radial_error_) / 0.02;
            last_radial_error_ = radial_error;

            // PID 总修正量（正值表示需要向圆心方向移动）
            double correction = p_term + i_term + d_term;
            double max_correction = linear_speed_ * 0.8;
            if (correction >  max_correction) correction =  max_correction;
            if (correction < -max_correction) correction = -max_correction;

            // ----------------------------------------------------------------
            // 步骤 4：完成判断
            // ----------------------------------------------------------------
            if (std::abs(accumulated_angle_) >= 2.0 * M_PI) {
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                cmd_vel_pub_->publish(twist);

                RCLCPP_INFO(this->get_logger(), "画圆完成！");
                RCLCPP_INFO(this->get_logger(),
                            "累计极角: %.3f rad (%.1f°)",
                            accumulated_angle_,
                            accumulated_angle_ * 180.0 / M_PI);
                RCLCPP_INFO(this->get_logger(),
                            "最大径向误差: %.4fm (%.2f%%)",
                            max_radial_error_,
                            max_radial_error_ / radius_ * 100.0);
                RCLCPP_INFO(this->get_logger(),
                            "终点距圆心: %.3fm (目标 %.3fm, 误差 %.2f%%)",
                            r, radius_,
                            abs_error / radius_ * 100.0);

                if (max_radial_error_ <= error_threshold_) {
                    RCLCPP_INFO(this->get_logger(),
                                "✓ 最大径向误差 %.2f%% 在 5%% 以内，符合要求",
                                max_radial_error_ / radius_ * 100.0);
                } else {
                    RCLCPP_WARN(this->get_logger(),
                                "✗ 最大径向误差 %.2f%% 超过 5%%，"
                                "建议增大 kp 或降低 linear_speed",
                                max_radial_error_ / radius_ * 100.0);
                }

                state_ = "DONE";
                return;
            }

            // ----------------------------------------------------------------
            // 步骤 5：前馈 + PID → 世界坐标系速度
            // ----------------------------------------------------------------
            // 切向前馈（世界坐标系，逆时针圆周运动）
            double v_w_x_ff = -linear_speed_ * std::sin(polar_angle);
            double v_w_y_ff =  linear_speed_ * std::cos(polar_angle);

            // 径向修正（世界坐标系）
            //   单位径向向量（从圆心指向外）：(cos α, sin α) = (dx/r, dy/r)
            //   e_r > 0（在圆外）→ 需要朝向圆心（-径向方向）→ -correction * unit_r
            double radial_ux = dx / r;
            double radial_uy = dy / r;
            double v_w_x_corr = -correction * radial_ux;
            double v_w_y_corr = -correction * radial_uy;

            // 合成世界坐标系速度
            double v_w_x = v_w_x_ff + v_w_x_corr;
            double v_w_y = v_w_y_ff + v_w_y_corr;

            // ----------------------------------------------------------------
            // 步骤 6：世界坐标系 → 机体坐标系（航向 θ = body_yaw_ 固定）
            // ----------------------------------------------------------------
            // 旋转矩阵（世界 → 机体）：
            //   v_body_x =  v_w_x * cos(θ) + v_w_y * sin(θ)
            //   v_body_y = -v_w_x * sin(θ) + v_w_y * cos(θ)
            double cos_yaw = std::cos(body_yaw_);
            double sin_yaw = std::sin(body_yaw_);
            twist.linear.x =  v_w_x * cos_yaw + v_w_y * sin_yaw;
            twist.linear.y = -v_w_x * sin_yaw + v_w_y * cos_yaw;

            // ----------------------------------------------------------------
            // 步骤 7：周期性日志（每 50 帧 ≈ 1 秒）
            // ----------------------------------------------------------------
            if (++log_counter_ % 50 == 0) {
                RCLCPP_INFO(this->get_logger(),
                            "[画圆中] r=%.3fm R=%.3fm "
                            "径向误差=%.4fm (%.2f%%) "
                            "累计极角=%.1f° 积分=%.3f "
                            "v_body=(%.3f, %.3f)",
                            r, radius_,
                            radial_error,
                            radial_error / radius_ * 100.0,
                            accumulated_angle_ * 180.0 / M_PI,
                            integral_error_,
                            twist.linear.x, twist.linear.y);
            }

        // ====================================================================
        // 【DONE】保持零速度
        // ====================================================================
        } else if (state_ == "DONE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;

        // ====================================================================
        // 【IDLE】等待里程计
        // ====================================================================
        } else if (state_ == "IDLE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
        }

        cmd_vel_pub_->publish(twist);
    }

private:
    // ========================================================================
    // ROS2 通信接口
    // ========================================================================
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr      path_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr                            timer_;
    nav_msgs::msg::Path                                     path_msg_;

    // ========================================================================
    // 运动参数
    // ========================================================================
    double radius_;          ///< 目标圆半径（米）
    double linear_speed_;    ///< 圆周运动线速度（m/s）
    double a_decel_;         ///< 阶段 1 减速度（m/s²）
    double kp_, ki_, kd_;    ///< PID 增益
    double integral_max_;    ///< 积分饱和上限
    double error_threshold_; ///< 5% 径向误差阈值

    // ========================================================================
    // 状态机变量
    // ========================================================================
    std::string state_;      ///< "IDLE" / "MOVE_TO_CIRCLE" / "DRAW_CIRCLE" / "DONE"
    double center_x_;        ///< 圆心 X（= 启动位置）
    double center_y_;        ///< 圆心 Y
    double body_yaw_;        ///< 锁定航向（全程不变）
    double move_start_x_;    ///< 阶段 1 起点 X
    double move_start_y_;    ///< 阶段 1 起点 Y
    double current_x_;       ///< 当前 X
    double current_y_;       ///< 当前 Y
    double current_yaw_;     ///< 当前航向（仅日志用）
    bool   odom_received_;   ///< 是否已收到里程计

    // ========================================================================
    // 画圆阶段专用变量
    // ========================================================================
    double accumulated_angle_;   ///< 累计极角变化（弧度）
    double last_polar_angle_;    ///< 上一帧极角
    bool   has_last_polar_angle_;///< 是否已有上一帧极角
    double max_radial_error_;    ///< 最大 |径向误差|
    double integral_error_;      ///< 积分累积值
    double last_radial_error_;   ///< 上一帧径向误差（D 项用）
    int    log_counter_;         ///< 日志帧计数器

public:
    /**
     * @brief 停止机器人运动（程序退出前的安全调用）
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
 * @brief ROS2 节点主函数
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DrawCircleMecanum>();

    try {
        rclcpp::spin(node);
    } catch (...) {
    }

    node->stop();
    rclcpp::shutdown();
    return 0;
}