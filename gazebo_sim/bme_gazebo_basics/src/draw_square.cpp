/**
 * @file draw_square.cpp
 * @brief 麦克纳姆轮机器人画正方形运动控制节点（C++版）
 *
 * 功能说明：
 *   1. 订阅 /odom 里程计话题，获取机器人当前位姿（位置+航向角）
 *   2. 通过状态机控制机器人走正方形：前进→旋转90°→前进→旋转90°...（重复4次）
 *   3. 发布 /cmd_vel 速度指令控制机器人运动
 *   4. 发布 /trajectory 轨迹路径，可在 RViz2 中可视化运动轨迹
 *   5. 旋转时采用减速控制，避免超调
 *
 * 使用方法：
 *   ros2 run bme_gazebo_basics draw_square_cpp
 *   ros2 run bme_gazebo_basics draw_square_cpp --ros-args -p side_length:=2.0 -p linear_speed:=0.5
 */

#include <rclcpp/rclcpp.hpp>              // ROS2 C++ 核心库
#include <geometry_msgs/msg/twist.hpp>    // 速度指令消息（线速度+角速度）
#include <geometry_msgs/msg/pose_stamped.hpp>  // 带时间戳的位姿消息
#include <nav_msgs/msg/odometry.hpp>      // 里程计消息（位置+姿态+速度）
#include <nav_msgs/msg/path.hpp>          // 轨迹路径消息（用于 RViz2 显示）
#include <cmath>                          // 数学函数（sin, cos, atan2, hypot 等）
#include <iostream>                       // 标准输入输出（用于交互式输入边长）
#include <string>                         // 字符串处理

/**
 * @class DrawSquare
 * @brief 画正方形控制器类
 *
 * 继承自 rclcpp::Node，实现一个完整的 ROS2 节点。
 * 内部使用状态机管理运动流程：IDLE → MOVE → TURN → MOVE → TURN ... → DONE
 */
class DrawSquare : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数
     *
     * 初始化流程：
     *   1. 声明并读取 ROS2 参数（边长、线速度、角速度）
     *   2. 若边长参数为 -1，则通过交互式输入获取边长
     *   3. 创建发布器（/cmd_vel 速度指令、/trajectory 轨迹路径）
     *   4. 创建订阅器（/odom 里程计数据）
     *   5. 创建定时器（10Hz 控制循环）
     *   6. 初始化状态机变量
     */
    DrawSquare() : Node("draw_square")
    {
        // ==================== 参数声明与读取 ====================
        // 声明参数：正方形边长（单位：米）。默认 -1.0 表示需要通过交互式输入
        this->declare_parameter("side_length", -1.0);
        // 声明参数：直线运动时的线速度（单位：m/s）
        this->declare_parameter("linear_speed", 0.3);
        // 声明参数：旋转运动时的角速度（单位：rad/s）
        this->declare_parameter("angular_speed", 0.5);

        // 获取参数值
        double side_length_param = this->get_parameter("side_length").as_double();
        linear_speed_ = this->get_parameter("linear_speed").as_double();
        angular_speed_ = this->get_parameter("angular_speed").as_double();

        // ==================== 交互式输入边长 ====================
        // 如果参数为 -1 或未指定（<=0），则通过命令行交互式输入边长
        if (side_length_param <= 0) {
            std::cout << "请输入正方形的边长（米）: ";
            std::string input;
            std::getline(std::cin, input);  // 读取一行输入
            try {
                side_length_ = std::stod(input);  // 字符串转 double
                if (side_length_ <= 0) {
                    RCLCPP_WARN(this->get_logger(), "输入值必须大于0，使用默认值 1.0m");
                    side_length_ = 1.0;
                }
            } catch (...) {
                // 捕获所有异常（如输入非数字）
                RCLCPP_WARN(this->get_logger(), "输入无效，使用默认值 1.0m");
                side_length_ = 1.0;
            }
        } else {
            side_length_ = side_length_param;
        }

        // ==================== 创建 ROS2 通信接口 ====================

        // 发布器1：向 /cmd_vel 话题发送速度指令
        // 消息类型：geometry_msgs::msg::Twist（包含 linear.x 和 angular.z）
        // 队列大小：10（防止消息堆积）
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // 发布器2：向 /trajectory 话题发送轨迹路径
        // 消息类型：nav_msgs::msg::Path（包含一系列位姿点）
        // 用于在 RViz2 中显示机器人走过的路线
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        // 订阅器：接收 /odom 里程计数据
        // 消息类型：nav_msgs::msg::Odometry（包含位置、姿态、线速度、角速度）
        // 回调函数：odom_callback（每次收到新数据时调用）
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawSquare::odom_callback, this, std::placeholders::_1));

        // 定时器：控制循环，频率 10Hz（周期 100ms）
        // 回调函数：control_loop（周期性执行运动控制逻辑）
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&DrawSquare::control_loop, this));

        // ==================== 初始化状态机变量 ====================
        state_ = "IDLE";          // 初始状态：空闲等待
        side_count_ = 0;          // 已完成边数计数器
        start_x_ = 0.0;           // 当前边起点 X 坐标
        start_y_ = 0.0;           // 当前边起点 Y 坐标
        start_yaw_ = 0.0;         // 当前旋转起点航向角
        current_x_ = 0.0;         // 当前 X 坐标
        current_y_ = 0.0;         // 当前 Y 坐标
        current_yaw_ = 0.0;       // 当前航向角
        odom_received_ = false;   // 是否已收到里程计数据的标志

        // 打印初始化信息
        RCLCPP_INFO(this->get_logger(), "初始化完成：边长=%.2fm, 线速度=%.2fm/s, 角速度=%.2frad/s",
                    side_length_, linear_speed_, angular_speed_);
        RCLCPP_INFO(this->get_logger(), "等待里程计数据...");
    }

private:
    /**
     * @brief 从四元数提取航向角 yaw（Z轴旋转角度）
     * @param q 输入的四元数（geometry_msgs::msg::Quaternion）
     * @return 航向角 yaw（单位：弧度，范围 [-pi, pi]）
     *
     * 原理：使用四元数到欧拉角的转换公式
     *   yaw = atan2(2*(w*z + x*y), 1 - 2*(y² + z²))
     */
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
    {
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief 将角度归一化到 [-pi, pi] 范围
     * @param angle 输入角度（单位：弧度）
     * @return 归一化后的角度
     *
     * 作用：处理角度环绕问题，例如 370° 归一化为 10°，-400° 归一化为 -40°
     */
    double normalize_angle(double angle)
    {
        while (angle > M_PI) {
            angle -= 2.0 * M_PI;  // 大于 pi 时减 2pi
        }
        while (angle < -M_PI) {
            angle += 2.0 * M_PI;  // 小于 -pi 时加 2pi
        }
        return angle;
    }

    /**
     * @brief 里程计数据回调函数
     * @param msg 里程计消息指针（包含时间戳、坐标系、位姿、速度等）
     *
     * 功能：
     *   1. 提取当前位置（x, y）和航向角 yaw
     *   2. 记录轨迹点并发布到 /trajectory（用于 RViz2 显示路线）
     *   3. 首次收到数据时，自动开始运动（从 IDLE 切换到 MOVE）
     */
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        // 提取当前位置（相对于 odom 坐标系）
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        // 从四元数提取航向角（机器人朝向）
        current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

        // ==================== 记录并发布轨迹 ====================
        // 创建带时间戳的位姿点
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = msg->header;      // 复制时间戳和坐标系信息
        pose_stamped.pose = msg->pose.pose;     // 复制位姿数据

        // 添加到路径消息中
        path_msg_.header = msg->header;         // 更新路径头信息
        path_msg_.poses.push_back(pose_stamped); // 追加当前位姿到路径列表

        // 发布轨迹消息，RViz2 订阅后可显示完整路线
        path_pub_->publish(path_msg_);

        // ==================== 首次收到数据时启动运动 ====================
        if (!odom_received_) {
            odom_received_ = true;
            RCLCPP_INFO(this->get_logger(), "收到里程计数据，准备开始运动");
            // 初始化第一条边的运动
            start_move();
        }
    }

    /**
     * @brief 开始前进一段边长
     *
     * 切换状态为 MOVE，并记录当前位置作为边的起点。
     * 后续 control_loop 中会通过比较当前位置与起点位置的距离来判断是否走完。
     */
    void start_move()
    {
        state_ = "MOVE";            // 切换到前进状态
        start_x_ = current_x_;      // 记录起点 X
        start_y_ = current_y_;      // 记录起点 Y
        RCLCPP_INFO(this->get_logger(), "=== 第 %d 边：前进 %.2fm ===", side_count_ + 1, side_length_);
    }

    /**
     * @brief 开始旋转90度
     *
     * 切换状态为 TURN，并记录当前航向角作为旋转起点。
     * 后续 control_loop 中会通过比较当前航向角与起点航向角的差值来判断是否转够90度。
     */
    void start_turn()
    {
        state_ = "TURN";            // 切换到旋转状态
        start_yaw_ = current_yaw_;  // 记录旋转起点角度
        RCLCPP_INFO(this->get_logger(), "--- 旋转 90度 ---");
    }

    /**
     * @brief 主控制循环（10Hz 定时调用）
     *
     * 状态机逻辑：
     *   IDLE  : 等待里程计数据，不发送速度指令
     *   MOVE  : 直线前进，直到走够 side_length_ 米
     *   TURN  : 原地旋转，直到转够 90度（pi/2 弧度）
     *   DONE  : 正方形绘制完成，停止运动
     *
     * 旋转控制策略（减速控制）：
     *   - 剩余角度 > 0.5 rad（28度）：全速旋转
     *   - 剩余角度 <= 0.5 rad：线性减速，避免超调
     */
    void control_loop()
    {
        // 尚未收到里程计数据时不执行控制
        if (!odom_received_) {
            return;
        }

        // 创建速度指令消息
        geometry_msgs::msg::Twist twist;

        // ==================== MOVE 状态：直线前进 ====================
        if (state_ == "MOVE") {
            // 计算从起点出发的欧几里得距离
            // hypot(dx, dy) = sqrt(dx² + dy²)
            double distance = std::hypot(current_x_ - start_x_, current_y_ - start_y_);

            if (distance < side_length_) {
                // 尚未走够边长，继续全速前进
                twist.linear.x = linear_speed_;   // 向前的线速度
                twist.angular.z = 0.0;             // 无旋转
            } else {
                // 已走够边长，停止并切换到旋转状态
                twist.linear.x = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);      // 立即发送停止指令
                RCLCPP_INFO(this->get_logger(), "前进完成，已走 %.3fm", distance);
                start_turn();                       // 开始下一条边前的旋转
                return;
            }

        // ==================== TURN 状态：原地旋转90度 ====================
        } else if (state_ == "TURN") {
            // 计算已转角度（归一化到 [-pi, pi]）
            double angle_diff = normalize_angle(current_yaw_ - start_yaw_);
            double target_angle = M_PI / 2.0;       // 目标旋转角度：90度 = pi/2 弧度
            double remaining = target_angle - std::abs(angle_diff);  // 剩余未转角度

            if (remaining > 0.0) {
                // ---------- 减速控制逻辑 ----------
                // 目的：在接近目标角度时降低角速度，避免惯性超调
                //
                // 速度曲线：
                //   剩余角度 > 0.5 rad（约28度）：全速旋转（angular_speed_）
                //   剩余角度 0 ~ 0.5 rad：线性减速到 min_speed（0.1 rad/s）
                //
                // 数学公式：
                //   speed = min_speed + (angular_speed_ - min_speed) * (remaining / slow_threshold)

                double min_speed = 0.1;         // 最小角速度，确保还能继续转动
                double slow_threshold = 0.5;    // 减速阈值（开始减速的剩余角度）
                double speed;

                if (remaining > slow_threshold) {
                    // 距离目标还远，全速旋转
                    speed = angular_speed_;
                } else {
                    // 接近目标，线性减速
                    // remaining 从 slow_threshold→0 时，speed 从 angular_speed_→min_speed
                    speed = min_speed + (angular_speed_ - min_speed) * (remaining / slow_threshold);
                }

                twist.linear.x = 0.0;           // 无前进运动
                twist.angular.z = speed;        // 旋转（正值为逆时针/左转）
            } else {
                // 旋转完成（剩余角度 <= 0）
                twist.linear.x = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);   // 立即发送停止指令
                RCLCPP_INFO(this->get_logger(), "旋转完成，已转 %.1f度", angle_diff * 180.0 / M_PI);
                side_count_++;                   // 完成一边

                // 判断是否完成正方形（4条边）
                if (side_count_ >= 4) {
                    state_ = "DONE";
                    RCLCPP_INFO(this->get_logger(), "正方形绘制完成！");
                    return;
                } else {
                    // 开始下一条边
                    start_move();
                    return;
                }
            }

        // ==================== DONE 状态：运动完成 ====================
        } else if (state_ == "DONE") {
            twist.linear.x = 0.0;
            twist.angular.z = 0.0;

        // ==================== IDLE 状态：等待启动 ====================
        } else if (state_ == "IDLE") {
            twist.linear.x = 0.0;
            twist.angular.z = 0.0;
        }

        // 发送速度指令到 /cmd_vel
        cmd_vel_pub_->publish(twist);
    }

private:
    // ==================== ROS2 通信接口 ====================
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;    ///< 速度指令发布器（/cmd_vel）
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;              ///< 轨迹路径发布器（/trajectory）
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;       ///< 里程计订阅器（/odom）
    rclcpp::TimerBase::SharedPtr timer_;                                       ///< 控制循环定时器（10Hz）
    nav_msgs::msg::Path path_msg_;                                             ///< 轨迹路径消息（累积存储所有位姿点）

    // ==================== 运动参数 ====================
    double side_length_;     ///< 正方形边长（单位：米）
    double linear_speed_;    ///< 直线运动线速度（单位：m/s）
    double angular_speed_;   ///< 旋转运动角速度（单位：rad/s）

    // ==================== 状态机变量 ====================
    std::string state_;      ///< 当前状态："IDLE" / "MOVE" / "TURN" / "DONE"
    int side_count_;         ///< 已完成边数（0~4）
    double start_x_;         ///< 当前边起点 X 坐标
    double start_y_;         ///< 当前边起点 Y 坐标
    double start_yaw_;       ///< 当前旋转起点航向角
    double current_x_;       ///< 机器人当前 X 坐标（来自里程计）
    double current_y_;       ///< 机器人当前 Y 坐标（来自里程计）
    double current_yaw_;     ///< 机器人当前航向角（来自里程计，单位：rad）
    bool odom_received_;     ///< 是否已收到首帧里程计数据

public:
    /**
     * @brief 停止机器人运动
     *
     * 向 /cmd_vel 发送零速度指令，使机器人停止。
     * 在程序退出时调用，防止机器人继续运动。
     */
    void stop()
    {
        geometry_msgs::msg::Twist stop_twist;
        stop_twist.linear.x = 0.0;   // 线速度归零
        stop_twist.angular.z = 0.0;  // 角速度归零
        cmd_vel_pub_->publish(stop_twist);
    }
};

/**
 * @brief 主函数
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组
 * @return 程序退出码（0 表示正常退出）
 *
 * 流程：
 *   1. 初始化 ROS2（rclcpp::init）
 *   2. 创建 DrawSquare 节点实例
 *   3. 进入 spin 循环（处理回调、定时器等）
 *   4. 捕获退出信号（Ctrl+C）后停止机器人并清理资源
 */
int main(int argc, char** argv)
{
    // 初始化 ROS2 客户端库
    rclcpp::init(argc, argv);

    // 创建 DrawSquare 节点（继承自 rclcpp::Node）
    auto node = std::make_shared<DrawSquare>();

    try {
        // 进入事件循环：处理订阅回调、定时器、服务等
        // 阻塞直到调用 rclcpp::shutdown() 或收到 SIGINT（Ctrl+C）
        rclcpp::spin(node);
    } catch (...) {
        // 捕获所有异常（如中断信号）
    }

    // 程序退出前停止机器人，防止继续运动
    node->stop();

    // 关闭 ROS2 客户端库，释放资源
    rclcpp::shutdown();
    return 0;
}