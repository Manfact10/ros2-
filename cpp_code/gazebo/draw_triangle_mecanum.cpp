/**
 * @file draw_triangle_mecanum.cpp
 * @brief 麦克纳姆轮机器人走等腰三角形（顶角120°，从顶点出发，左转逆时针，无旋转版）
 *
 * 利用麦克纳姆轮全向移动，机体航向不变（angular.z=0），通过 linear.x + linear.y
 * 组合平移。每段朝世界坐标系中的目标顶点闭环运动，自动修正斜向段的横向漂移。
 *
 * 走法（逆时针，从顶点出发）：
 *   第 1 段：顶点 → 底顶点 1（腰 L）
 *   第 2 段：底顶点 1 → 底顶点 2（底边 L·√3）
 *   第 3 段：底顶点 2 → 顶点（腰 L）
 */

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

class DrawTriangleMecanum : public rclcpp::Node
{
public:
    DrawTriangleMecanum() : Node("draw_triangle_mecanum")
    {
        this->declare_parameter("leg_length", -1.0);
        this->declare_parameter("linear_speed", 0.9);
        this->declare_parameter("a_decel", 1.5);
        this->declare_parameter("stop_tolerance", 0.01);
        this->declare_parameter("settle_ticks", 5);

        double leg_param = this->get_parameter("leg_length").as_double();
        linear_speed_    = this->get_parameter("linear_speed").as_double();
        a_decel_         = this->get_parameter("a_decel").as_double();
        stop_tolerance_  = this->get_parameter("stop_tolerance").as_double();
        settle_ticks_    = this->get_parameter("settle_ticks").as_int();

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

        base_length_ = leg_length_ * std::sqrt(3.0);

        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        path_pub_    = this->create_publisher<nav_msgs::msg::Path>("/trajectory", 10);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&DrawTriangleMecanum::odom_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(20),
            std::bind(&DrawTriangleMecanum::control_loop, this));

        state_          = "IDLE";
        segment_index_  = 0;
        body_yaw_       = 0.0;
        apex_x_         = 0.0;
        apex_y_         = 0.0;
        current_x_      = 0.0;
        current_y_      = 0.0;
        current_yaw_    = 0.0;
        odom_received_  = false;
        corners_ready_  = false;
        log_counter_    = 0;
        settle_counter_ = 0;

        RCLCPP_INFO(this->get_logger(),
                    "初始化完成：腰长=%.2fm, 底边=%.2fm, 线速度=%.2fm/s, 减速度=%.2fm/s²",
                    leg_length_, base_length_, linear_speed_, a_decel_);
        RCLCPP_INFO(this->get_logger(),
                    "运动方式：目标顶点闭环（腰1→底边→腰2，无旋转）");
        RCLCPP_INFO(this->get_logger(), "等待里程计数据...");
    }

private:
    double yaw_from_quaternion(const geometry_msgs::msg::Quaternion& q)
    {
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief 根据起点与航向，计算三角形三个顶点（世界坐标）
     *
     * corner[0] 顶点, corner[1] 底顶点1, corner[2] 底顶点2
     */
    void compute_corners()
    {
        corner_x_.resize(3);
        corner_y_.resize(3);

        double yaw = body_yaw_;
        double leg_dir = yaw;
        double base_dir = yaw + 150.0 * M_PI / 180.0;

        corner_x_[0] = apex_x_;
        corner_y_[0] = apex_y_;

        corner_x_[1] = apex_x_ + leg_length_ * std::cos(leg_dir);
        corner_y_[1] = apex_y_ + leg_length_ * std::sin(leg_dir);

        corner_x_[2] = corner_x_[1] + base_length_ * std::cos(base_dir);
        corner_y_[2] = corner_y_[1] + base_length_ * std::sin(base_dir);

        corners_ready_ = true;

        RCLCPP_INFO(this->get_logger(),
                    "目标顶点: 顶点(%.3f,%.3f) → 底1(%.3f,%.3f) → 底2(%.3f,%.3f)",
                    corner_x_[0], corner_y_[0],
                    corner_x_[1], corner_y_[1],
                    corner_x_[2], corner_y_[2]);
    }

    void get_segment_target(int seg, double& tx, double& ty) const
    {
        if (seg == 0) {
            tx = corner_x_[1];
            ty = corner_y_[1];
        } else if (seg == 1) {
            tx = corner_x_[2];
            ty = corner_y_[2];
        } else {
            tx = corner_x_[0];
            ty = corner_y_[0];
        }
    }

    double segment_nominal_length(int seg) const
    {
        if (seg == 0 || seg == 2) return leg_length_;
        return base_length_;
    }

    /**
     * @brief 朝世界坐标目标点发送机体速度（不改变航向）
     */
    void fill_speed_toward(geometry_msgs::msg::Twist& twist,
                           double target_x, double target_y, double speed)
    {
        double dx = target_x - current_x_;
        double dy = target_y - current_y_;
        double world_angle = std::atan2(dy, dx);
        double body_angle = world_angle - current_yaw_;

        twist.linear.x  = speed * std::cos(body_angle);
        twist.linear.y  = speed * std::sin(body_angle);
        twist.linear.z  = 0.0;
        twist.angular.x = 0.0;
        twist.angular.y = 0.0;
        twist.angular.z = 0.0;
    }

    const char* segment_name(int index)
    {
        static const char* names[3] = {"腰1", "底边", "腰2"};
        if (index >= 0 && index < 3) return names[index];
        return "未知";
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_   = msg->pose.pose.position.x;
        current_y_   = msg->pose.pose.position.y;
        current_yaw_ = yaw_from_quaternion(msg->pose.pose.orientation);

        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = msg->header;
        pose_stamped.pose   = msg->pose.pose;

        path_msg_.header = msg->header;
        path_msg_.poses.push_back(pose_stamped);
        path_pub_->publish(path_msg_);

        if (!odom_received_) {
            odom_received_ = true;
            body_yaw_ = current_yaw_;
            apex_x_   = current_x_;
            apex_y_   = current_y_;
            compute_corners();
            RCLCPP_INFO(this->get_logger(),
                        "收到里程计数据，起点位置: (%.3f, %.3f), 航向=%.1f°",
                        current_x_, current_y_, current_yaw_ * 180.0 / M_PI);
            start_next_segment();
        }
    }

    void start_next_segment()
    {
        state_ = "MOVE";
        seg_start_x_ = current_x_;
        seg_start_y_ = current_y_;

        double tx = 0.0, ty = 0.0;
        get_segment_target(segment_index_, tx, ty);

        RCLCPP_INFO(this->get_logger(),
                    "=== 第 %d 段（%s）：目标(%.3f, %.3f)，段长 %.3fm ===",
                    segment_index_ + 1, segment_name(segment_index_),
                    tx, ty, segment_nominal_length(segment_index_));
    }

    void control_loop()
    {
        if (!odom_received_ || !corners_ready_) return;

        geometry_msgs::msg::Twist twist;

        if (state_ == "MOVE") {
            double tx = 0.0, ty = 0.0;
            get_segment_target(segment_index_, tx, ty);

            double dx = tx - current_x_;
            double dy = ty - current_y_;
            double s_rem = std::hypot(dx, dy);
            double d_decel = (linear_speed_ * linear_speed_) / (2.0 * a_decel_);

            if (s_rem > stop_tolerance_) {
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
                fill_speed_toward(twist, tx, ty, speed);

                if (++log_counter_ % 50 == 0) {
                    double traveled = std::hypot(current_x_ - seg_start_x_,
                                                 current_y_ - seg_start_y_);
                    RCLCPP_INFO(this->get_logger(),
                                "[MOVE] 段%d 已走=%.3fm, 距目标=%.3fm, 速度=%.3fm/s",
                                segment_index_ + 1, traveled, s_rem, speed);
                }
            } else {
                twist.linear.x = 0.0;
                twist.linear.y = 0.0;
                twist.angular.z = 0.0;
                cmd_vel_pub_->publish(twist);

                double traveled = std::hypot(current_x_ - seg_start_x_,
                                             current_y_ - seg_start_y_);
                double target_err = std::hypot(current_x_ - tx, current_y_ - ty);
                RCLCPP_INFO(this->get_logger(),
                            "第 %d 段完成，实际位移=%.3fm，到目标偏差=%.4fm",
                            segment_index_ + 1, traveled, target_err);

                segment_index_++;
                if (segment_index_ >= 3) {
                    state_ = "DONE";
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
                    state_ = "SETTLE";
                    settle_counter_ = settle_ticks_;
                }
                return;
            }

        } else if (state_ == "SETTLE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = 0.0;
            if (--settle_counter_ <= 0) {
                start_next_segment();
            }

        } else if (state_ == "DONE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = 0.0;

        } else if (state_ == "IDLE") {
            twist.linear.x = 0.0;
            twist.linear.y = 0.0;
            twist.angular.z = 0.0;
        }

        cmd_vel_pub_->publish(twist);
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    nav_msgs::msg::Path path_msg_;

    double leg_length_;
    double base_length_;
    double linear_speed_;
    double a_decel_;
    double stop_tolerance_;
    int settle_ticks_;

    std::vector<double> corner_x_;
    std::vector<double> corner_y_;

    std::string state_;
    int segment_index_;

    double body_yaw_;
    double apex_x_;
    double apex_y_;
    double seg_start_x_;
    double seg_start_y_;

    double current_x_;
    double current_y_;
    double current_yaw_;

    bool odom_received_;
    bool corners_ready_;
    int log_counter_;
    int settle_counter_;

public:
    void stop()
    {
        geometry_msgs::msg::Twist stop_twist;
        stop_twist.linear.x  = 0.0;
        stop_twist.linear.y  = 0.0;
        stop_twist.angular.z = 0.0;
        cmd_vel_pub_->publish(stop_twist);
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<DrawTriangleMecanum>();

    try {
        rclcpp::spin(node);
    } catch (...) {
    }

    node->stop();
    rclcpp::shutdown();
    return 0;
}
