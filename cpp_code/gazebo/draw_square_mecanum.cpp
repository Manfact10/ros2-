/**
 * @file draw_square_mecanum.cpp
 * @brief 麦克纳姆轮机器人走正方形（前进+平移+后退+平移，无旋转版）
 *
 * ============================================================================
 * 功能概述
 * ============================================================================
 * 利用麦克纳姆轮全向移动特性，机体全程不旋转即可走完一个正方形：
 *
 *   第 1 边：前进    （linear.x = +v）  沿机体 +x 方向走 side_length 米
 *   第 2 边：左平移  （linear.y = +v）  沿机体 +y 方向走 side_length 米
 *   第 3 边：后退    （linear.x = -v）  沿机体 -x 方向走 side_length 米
 *   第 4 边：右平移  （linear.y = -v）  沿机体 -y 方向走 side_length 米
 *
 * 四条边走完后机器人回到起点，轨迹构成一个与初始航向对齐的正方形。
 *
 * 与 draw_square.cpp 的区别：
 *   · draw_square.cpp   ：前进→原地旋转90°→前进→...（差速轮风格）
 *   · draw_square_mecanum：前进→平移→后退→平移（麦克纳姆轮全向风格，无旋转）
 *
 * ============================================================================
 * 关键技术点
 * ============================================================================
 *   1. 距离跟踪：将世界坐标系位移投影到当前边的运动方向上，得到已走距离。
 *      · 前进/后退：投影到机体 x 轴方向 (cosθ, sinθ)
 *      · 左/右平移：投影到机体 y 轴方向 (-sinθ, cosθ)
 *      · 使用每条边起点处的航向角 start_yaw_ 计算方向，对微小航向漂移更鲁棒。
 *
 *   2. 减速控制：每条边末端采用平方根减速 v = √(2·a·s_rem)，
 *      避免高速（0.9 m/s）下惯性冲过目标导致超调。
 *
 *   3. 50Hz 控制频率：减少速度指令离散化带来的超调（参考项目经验）。
 *
 *   4. 轨迹发布：每帧将当前位姿追加到 nav_msgs/Path 并发布到 /trajectory，
 *      RViz2 中添加 Path Display 即可看到正方形轨迹。
 *
 * ============================================================================
 * 使用方法
 * ============================================================================
 *   交互式输入边长：
 *     ros2 run bme_gazebo_basics draw_square_mecanum_cpp
 *
 *   通过参数指定边长和线速度（推荐）：
 *     ros2 run bme_gazebo_basics draw_square_mecanum_cpp \
 *       --ros-args -p side_length:=2.0 -p linear_speed:=0.9
 */

#include <rclcpp/rclcpp.hpp>              // ROS2 C++ 核心库（节点、日志、参数、定时器等）
#include <geometry_msgs/msg/twist.hpp>    // 速度指令消息（linear 线速度 + angular 角速度）
#include <geometry_msgs/msg/pose_stamped.hpp>  // 带时间戳+坐标系的位姿（用于轨迹消息元素）
#include <nav_msgs/msg/odometry.hpp>      // 里程计消息（位置+姿态+速度估计）
#include <nav_msgs/msg/path.hpp>          // 轨迹路径消息（一连串 PoseStamped，RViz2 可视化）
#include <cmath>                          // 数学函数：sin/cos/atan2/hypot/M_PI 等
#include <iostream>                       // 标准输入输出（交互式输入边长）
#include <string>                         // std::string（处理输入字符串）

/**
 * @brief 四条边的运动类型枚举
 *
 * 麦克纳姆轮可在不旋转机体的前提下沿任意方向移动，
 * 这里将正方形的四条边分别映射到四种基本运动方向。
 */
enum class SideType {
    FORWARD = 0,     // 前进：linear.x = +v，沿机体 +x 方向
    LATERAL_LEFT = 1, // 左平移：linear.y = +v，沿机体 +y 方向
    BACKWARD = 2,    // 后退：linear.x = -v，沿机体 -x 方向
    LATERAL_RIGHT = 3 // 右平移：linear.y = -v，沿机体 -y 方向
};

/**
 * @class DrawSquareMecanum
 * @brief 麦克纳姆轮走正方形控制器（前进+平移+后退+平移，无旋转）
 *
 * 状态机流程：
 *
 *   ┌────────┐  收到首帧里程计  ┌──────────────────────────────┐
 *   │  IDLE  │ ──────────────▶ │  MOVE（依次走 4 条边）        │
 *   └────────┘                  └──────────────┬───────────────┘
 *                                                │ 4 条边全部走完
 *                                                ▼
 *                                          ┌──────────┐
 *                                          │   DONE   │
 *                                          └──────────┘
 *
 * MOVE 状态内部通过 side_index_ (0~3) 区分当前处于哪条边：
 *   0 → FORWARD      （前进）
 *   1 → LATERAL_LEFT （左平移）
 *   2 → BACKWARD     （后退）
 *   3 → LATERAL_RIGHT（右平移）
 */
class DrawSquareMecanum : public rclcpp::Node
{
public:
    /**
     * @brief 构造函数：创建节点 "draw_square_mecanum" 并完成全部初始化
     *
     * 执行顺序：
     *   ① 声明并读取 ROS2 参数（side_length、linear_speed、a_decel）
     *   ② 若 side_length ≤ 0，则通过 stdin 交互式输入边长
     *   ③ 创建 /cmd_vel、/trajectory 两个发布器
     *   ④ 创建 /odom 订阅器，回调中更新位姿、发布轨迹、触发启动
     *   ⑤ 创建 50Hz 定时器，周期性调用 control_loop()
     *   ⑥ 初始化所有状态机变量，打印参数摘要
     */
    DrawSquareMecanum() : Node("draw_square_mecanum")
    {
        // ====================================================================
        // ① 声明并读取 ROS2 参数
        // ====================================================================
        // side_length ：正方形边长（米），默认 -1.0 表示需要交互式输入
        this->declare_parameter("side_length", -1.0);

        // linear_speed ：四条边共用的线速度大小（m/s）
        //   · 默认 0.9 m/s（用户指定）
        //   · 配合末端平方根减速可将每条边终点误差控制在 1cm 以内
        this->declare_parameter("linear_speed", 0.9);

        // a_decel ：每条边末端的减速度（m/s²），用于平方根减速到 0
        //   · 1.5 m/s² 是麦克纳姆轮中等保守值，不打滑
        //   · 调大刹车更猛但可能打滑；调小需要更长减速段
        this->declare_parameter("a_decel", 1.5);

        // 读取参数实际值
        double side_param = this->get_parameter("side_length").as_double();
        linear_speed_ = this->get_parameter("linear_speed").as_double();
        a_decel_      = this->get_parameter("a_decel").as_double();

        // ====================================================================
        // ② 交互式输入边长（当参数未指定时）
        // ====================================================================
        if (side_param <= 0) {
            std::cout << "请输入正方形的边长（米）: ";
            std::string input;
            std::getline(std::cin, input);
            try {
                side_length_ = std::stod(input);
                if (side_length_ <= 0) {
                    RCLCPP_WARN(this->get_logger(),
                                "输入边长必须为正数，当前值=%.2f，使用默认值 1.0m",
                                side_length_);
                    side_length_ = 1.0;
                }
            } catch (...) {
                RCLCPP_WARN(this->get_logger(),
                            "输入解析失败（\"%s\"），使用默认边长 1.0m",
                            input.c_str());
                side_length_ = 1.0;
            }
        } else {
            side_length_ = side_param;
        }

        // ====================================================================
        // ③ 创建 ROS2 通信接口（发布器 + 订阅器 + 定时器）
        // ====================================================================

        // 发布器 1：向 /cmd_vel 发送速度指令
        //   麦克纳姆轮驱动插件同时响应 linear.x（前后）和 linear.y（左右平移）
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        // 发布器 2：向 /trajectory 发送历史轨迹（RViz2 Path Display 可视化）
        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        // 订阅器：接收 /odom 里程计数据
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawSquareMecanum::odom_callback, this, std::placeholders::_1));

        // 定时器：50Hz（20ms 周期）主控制循环
        //   · 高速（0.9 m/s）下低频控制会导致明显超调，50Hz 让速度指令更平滑
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DrawSquareMecanum::control_loop, this));

        // ====================================================================
        // ④ 初始化状态机变量
        // ====================================================================
        state_ = "IDLE";          // 初始：空闲等待里程计
        side_index_ = 0;          // 当前边索引（0~3）
        start_x_ = 0.0;           // 当前边起点 X（世界坐标）
        start_y_ = 0.0;           // 当前边起点 Y（世界坐标）
        start_yaw_ = 0.0;         // 当前边起点航向（用于计算投影方向）
        current_x_ = 0.0;         // 机器人当前 X（里程计更新）
        current_y_ = 0.0;         // 机器人当前 Y（里程计更新）
        current_yaw_ = 0.0;       // 机器人当前航向（弧度）
        odom_received_ = false;   // 是否已收到过里程计
        log_counter_ = 0;         // 日志帧计数器

        // 打印初始化摘要
        RCLCPP_INFO(this->get_logger(),
                    "初始化完成：边长=%.2fm, 线速度=%.2fm/s, 减速度=%.2fm/s²",
                    side_length_, linear_speed_, a_decel_);
        RCLCPP_INFO(this->get_logger(),
                    "运动方式：前进→左平移→后退→右平移（无旋转）");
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
     * @brief 计算当前边已走的投影距离
     * @param dx 当前位置相对边起点的 X 位移（世界坐标）
     * @param dy 当前位置相对边起点的 Y 位移（世界坐标）
     * @param yaw 边起点处的航向角（弧度）
     * @param type 当前边的运动类型
     * @return 沿运动方向的投影距离（非负，表示已走距离）
     *
     * 原理：
     *   机体 x 轴在世界坐标中的方向向量 = (cosθ, sinθ)
     *   机体 y 轴在世界坐标中的方向向量 = (-sinθ, cosθ)
     *
     *   前进  ：投影到机体 x 轴 → d = dx·cosθ + dy·sinθ
     *   左平移：投影到机体 y 轴 → d = -dx·sinθ + dy·cosθ
     *   后退  ：投影到机体 -x 轴 → d = -(dx·cosθ + dy·sinθ)
     *   右平移：投影到机体 -y 轴 → d = -(-dx·sinθ + dy·cosθ) = dx·sinθ - dy·cosθ
     *
     * 这样无论机器人初始朝向如何，投影距离都正确反映"沿该边走了多远"。
     */
    double projected_distance(double dx, double dy, double yaw, SideType type)
    {
        double cos_y = std::cos(yaw);
        double sin_y = std::sin(yaw);

        switch (type) {
            case SideType::FORWARD:
                // 沿机体 +x 方向投影
                return dx * cos_y + dy * sin_y;
            case SideType::LATERAL_LEFT:
                // 沿机体 +y 方向投影
                return -dx * sin_y + dy * cos_y;
            case SideType::BACKWARD:
                // 沿机体 -x 方向投影（取负号使距离为正）
                return -(dx * cos_y + dy * sin_y);
            case SideType::LATERAL_RIGHT:
                // 沿机体 -y 方向投影（取负号使距离为正）
                return -(-dx * sin_y + dy * cos_y);
            default:
                return 0.0;
        }
    }

    /**
     * @brief 将计算好的速度大小填入 Twist 消息的正确字段
     * @param twist 速度指令消息（引用传递，直接修改）
     * @param type 当前边的运动类型
     * @param speed 速度大小（非负，m/s）
     *
     * 根据边的类型，速度填入 linear.x 或 linear.y，并带正确符号：
     *   前进    → linear.x = +speed
     *   左平移  → linear.y = +speed
     *   后退    → linear.x = -speed
     *   右平移  → linear.y = -speed
     *
     * angular.z 始终为 0（不旋转机体）。
     */
    void fill_speed(geometry_msgs::msg::Twist& twist, SideType type, double speed)
    {
        twist.linear.z  = 0.0;
        twist.angular.x = 0.0;
        twist.angular.y = 0.0;
        twist.angular.z = 0.0;  // 全程不旋转

        switch (type) {
            case SideType::FORWARD:
                twist.linear.x =  speed;
                twist.linear.y =  0.0;
                break;
            case SideType::LATERAL_LEFT:
                twist.linear.x =  0.0;
                twist.linear.y =  speed;
                break;
            case SideType::BACKWARD:
                twist.linear.x = -speed;
                twist.linear.y =  0.0;
                break;
            case SideType::LATERAL_RIGHT:
                twist.linear.x =  0.0;
                twist.linear.y = -speed;
                break;
        }
    }

    /**
     * @brief 获取当前边类型的可读名称（用于日志打印）
     */
    const char* side_name(SideType type)
    {
        switch (type) {
            case SideType::FORWARD:       return "前进";
            case SideType::LATERAL_LEFT:  return "左平移";
            case SideType::BACKWARD:      return "后退";
            case SideType::LATERAL_RIGHT: return "右平移";
            default:                      return "未知";
        }
    }

    /**
     * @brief /odom 里程计回调：每帧新里程计数据到达时调用
     *
     * 处理流程：
     *   ① 从 msg.pose.pose.position 提取 x, y
     *   ② 从 msg.pose.pose.orientation 四元数提取 yaw
     *   ③ 把当前位姿追加到 path_msg_，并发布 /trajectory（RViz2 可视化）
     *   ④ 首次收到时：切换状态启动第 1 条边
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

        // ④ 首次收到里程计：启动第 1 条边
        if (!odom_received_) {
            odom_received_ = true;
            RCLCPP_INFO(this->get_logger(),
                        "收到里程计数据，起点位置: (%.3f, %.3f), 航向=%.1f°",
                        current_x_, current_y_, current_yaw_ * 180.0 / M_PI);
            start_next_side();
        }
    }

    /**
     * @brief 启动下一条边
     *
     * 做三件事：
     *   · 切换状态机到 "MOVE"
     *   · 把当前位置和航向保存为当前边的起点，后续 control_loop
     *     用投影距离判断是否走够 side_length_ 米
     *   · 打印日志：明确进入第几条边、运动类型
     */
    void start_next_side()
    {
        state_ = "MOVE";
        start_x_   = current_x_;
        start_y_   = current_y_;
        start_yaw_ = current_yaw_;

        SideType type = static_cast<SideType>(side_index_);
        RCLCPP_INFO(this->get_logger(),
                    "=== 第 %d 边：%s %.2fm ===",
                    side_index_ + 1, side_name(type), side_length_);
    }

    /**
     * @brief 主控制循环（50Hz，每 20ms 执行一次）
     *
     * 状态机逻辑：
     *   IDLE ：等待里程计，不发送速度指令
     *   MOVE ：根据 side_index_ 执行对应方向的运动，末端平方根减速
     *   DONE ：正方形完成，保持零速度
     *
     * MOVE 状态内部控制流程（每条边）：
     *   1. 计算已走投影距离 dist = projected_distance(dx, dy, start_yaw_, type)
     *   2. 剩余距离 s_rem = side_length - dist
     *   3. 减速段距离 d_decel = v² / (2·a)
     *   4. s_rem > d_decel：匀速段，speed = linear_speed
     *   5. 0.01 < s_rem ≤ d_decel：平方根减速段，speed = √(2·a·s_rem)
     *   6. s_rem ≤ 0.01：该边完成 → 切换到下一条边或 DONE
     */
    void control_loop()
    {
        // 里程计尚未到达则不输出任何指令
        if (!odom_received_) return;

        geometry_msgs::msg::Twist twist;

        // ====================================================================
        // 【MOVE 状态】走当前边
        // ====================================================================
        if (state_ == "MOVE") {
            SideType type = static_cast<SideType>(side_index_);

            // 计算从边起点出发的位移
            double dx = current_x_ - start_x_;
            double dy = current_y_ - start_y_;

            // 投影到当前边运动方向，得到已走距离（非负）
            double dist = projected_distance(dx, dy, start_yaw_, type);

            // 剩余距离
            double s_rem = side_length_ - dist;

            // 减速段距离：从 linear_speed 平方根减速到 0 所需距离
            //   d_decel = v_max² / (2·a_decel)
            double d_decel = (linear_speed_ * linear_speed_) / (2.0 * a_decel_);

            if (s_rem > 0.01) {
                double speed;
                if (s_rem > d_decel) {
                    // 匀速段：全速前进/平移/后退
                    speed = linear_speed_;
                } else {
                    // 减速段：v = √(2·a·s_rem)，s_rem→0 时 v→0
                    double v_sq = 2.0 * a_decel_ * s_rem;
                    double v_max_sq = linear_speed_ * linear_speed_;
                    if (v_sq > v_max_sq) v_sq = v_max_sq;
                    speed = std::sqrt(v_sq);
                    // 最低速度 0.05，防止卡死
                    if (speed < 0.05) speed = 0.05;
                }
                // 根据边的类型填入正确的速度字段和符号
                fill_speed(twist, type, speed);

                // 周期性日志（每 50 帧 ≈ 1 秒打印一次）
                if (++log_counter_ % 50 == 0) {
                    RCLCPP_INFO(this->get_logger(),
                                "[%s] 已走=%.3fm / %.3fm, 剩余=%.3fm, 速度=%.3fm/s",
                                side_name(type), dist, side_length_, s_rem, speed);
                }
            } else {
                // 该边完成 → 停止 → 切换到下一条边
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);
                RCLCPP_INFO(this->get_logger(),
                            "第 %d 边（%s）完成，实际走了 %.3fm",
                            side_index_ + 1, side_name(type), dist);

                side_index_++;
                if (side_index_ >= 4) {
                    // 四条边全部走完
                    state_ = "DONE";
                    double return_err = std::hypot(current_x_ - start_x_,
                                                   current_y_ - start_y_);
                    RCLCPP_INFO(this->get_logger(), "正方形绘制完成！");
                    RCLCPP_INFO(this->get_logger(),
                                "当前位置: (%.3f, %.3f), 航向=%.1f°",
                                current_x_, current_y_,
                                current_yaw_ * 180.0 / M_PI);
                    RCLCPP_INFO(this->get_logger(),
                                "回到起点偏差: %.4fm", return_err);
                } else {
                    // 开始下一条边
                    start_next_side();
                }
                return;
            }

        // ====================================================================
        // 【DONE 状态】正方形完成 → 保持零速度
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

    /// 正方形边长（米）
    double side_length_;

    /// 四条边共用的线速度大小（m/s）
    double linear_speed_;

    /// 每条边末端的减速度（m/s²），用于平方根减速到 0
    double a_decel_;

    // ========================================================================
    // 状态机变量
    // ========================================================================

    /// 当前状态："IDLE" / "MOVE" / "DONE"
    std::string state_;

    /// 当前边索引（0=前进, 1=左平移, 2=后退, 3=右平移）
    int side_index_;

    /// 当前边起点 X 坐标（世界坐标系）
    double start_x_;
    /// 当前边起点 Y 坐标
    double start_y_;
    /// 当前边起点航向角（弧度），用于计算投影方向
    double start_yaw_;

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
 *   ② 创建 DrawSquareMecanum 节点实例
 *   ③ rclcpp::spin：进入事件循环，阻塞分发回调
 *   ④ node->stop()：退出前下发停止指令（安全保障）
 *   ⑤ rclcpp::shutdown：清理 ROS2 资源
 */
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DrawSquareMecanum>();

    try {
        rclcpp::spin(node);
    } catch (...) {
        // 捕获异常，保证后续 stop() 与 shutdown() 被执行
    }

    node->stop();
    rclcpp::shutdown();
    return 0;
}
