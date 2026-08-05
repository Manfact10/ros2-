#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState  
from geometry_msgs.msg import Twist
import copy
import pygame

class JoyRobotControl(Node):
    def __init__(self):
        super().__init__('joy_robot_control_node')
        
        self.arm_joint_angles = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.arm_run_time = 1000
        self.has_got_initial_joint_state = False
        
        self.last_twist = Twist()
        self.last_arm_data = None
        self.epsilon = 1e-6
        
        self.sub_joint = self.create_subscription(
            JointState, '/joint_states', self.joint_states_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_arm = self.create_publisher(JointState, '/ik_states', 10)

        self.deadzone = 0.1
        self.max_linear_speed = 0.3
        self.max_angular_speed = 1.0
        self.arm_step = 0.02
        self.arm_joint_limits = [
                (-2.33, 2.33),   # 关节1
                (-1.57, 1.57),   # 关节2
                (-2.33, 2.33),   # 关节3
                (-1.57, 1.57),   # 关节4
                (-2.33, 2.33),   # 关节5
                (-0.3, 1.1),     # 关节6
        ]
        
        # ===== pygame初始化 =====
        pygame.init()
        pygame.joystick.init()
        self.joystick = None
        self.joystick_axis_num = 0
        self.joystick_btn_num = 0
        self.joystick_hat_num = 0
        self.joystick_connected = False
        self.last_joystick_state = False

        # 程序启动时 正常初始化手柄
        if pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            self.joystick_axis_num = self.joystick.get_numaxes()
            self.joystick_btn_num = self.joystick.get_numbuttons()
            self.joystick_hat_num = self.joystick.get_numhats()
            self.joystick_connected = True
            self.get_logger().info(f"启动成功: 连接手柄 {self.joystick.get_name()}")
        else:
            self.get_logger().error("启动时未检测到手柄 /dev/input/js0")

        self.joystick_timer = self.create_timer(0.02, self.read_joystick_data)
        self.get_logger().info("Joy机器人控制节点已启动，等待初始关节状态...")

    def is_twist_equal(self, twist1, twist2):
        return (abs(twist1.linear.x - twist2.linear.x) < self.epsilon and
                abs(twist1.linear.y - twist2.linear.y) < self.epsilon and
                abs(twist1.angular.z - twist2.angular.z) < self.epsilon)

    def is_arm_data_equal(self, data1, data2):
        if data1 is None or data2 is None:
            return False
        angles1, time1 = data1
        angles2, time2 = data2
        if abs(time1 - time2) >= self.epsilon:
            return False
        for a1, a2 in zip(angles1, angles2):
            if abs(a1 - a2) >= self.epsilon:
                return False
        return True

    def joint_states_callback(self, msg: JointState):
        if not self.has_got_initial_joint_state and len(msg.position) >= 6:
            joint_positions = list(msg.position)
            self.arm_joint_angles = joint_positions[4:10]
            self.has_got_initial_joint_state = True
            self.last_arm_data = (list(self.arm_joint_angles), self.arm_run_time)
            self.get_logger().info(f"已获取初始关节角度：{[round(angle, 2) for angle in self.arm_joint_angles]}")

    def check_joystick_connection(self):
        current_joystick_count = pygame.joystick.get_count()
        # 情况1: 手柄被拔掉 (连接→断开)
        if current_joystick_count == 0 and self.joystick_connected:
            self.get_logger().warn("手柄已断开！底盘紧急停止")
            self.joystick_connected = False
            if self.joystick:
                try: self.joystick.quit()
                except: pass
                self.joystick = None
            # 安全停机
            zero_twist = Twist()
            self.cmd_vel_pub.publish(zero_twist)
            self.last_twist = zero_twist
        elif current_joystick_count > 0 and not self.joystick_connected:
            # 仅在重连时 刷新一次手柄模块
            pygame.joystick.quit()
            pygame.joystick.init()
            try:
                self.joystick = pygame.joystick.Joystick(0)
                self.joystick.init()
                self.joystick_axis_num = self.joystick.get_numaxes()
                self.joystick_btn_num = self.joystick.get_numbuttons()
                self.joystick_hat_num = self.joystick.get_numhats()
                self.joystick_connected = True
                self.get_logger().info(f"手柄重连成功: {self.joystick.get_name()}")
            except Exception as e:
                self.get_logger().error(f"重连失败: {str(e)}")
                self.joystick = None

    def read_joystick_data(self):
        pygame.event.pump()
        # 检测手柄状态
        self.check_joystick_connection()

        if not self.joystick_connected or not self.has_got_initial_joint_state:
            return

        # ===== 读取轴/按键/十字键逻辑 =====
        axes = [0.0]*4
        if self.joystick_axis_num > 0: axes[0] = self.joystick.get_axis(0)  # 左摇杆左右
        if self.joystick_axis_num > 1: axes[1] = self.joystick.get_axis(1)  # 左摇杆上下
        if self.joystick_axis_num > 2: axes[2] = self.joystick.get_axis(2)  # 右摇杆上下
        if self.joystick_axis_num > 3: axes[3] = self.joystick.get_axis(3)  # 右摇杆左右

        buttons = [0]*12
        for i in range(12):
            if i < self.joystick_btn_num:
                buttons[i] = self.joystick.get_button(i)
        
        hat_x, hat_y = 0, 0
        if self.joystick_hat_num > 0:
            hat_x, hat_y = self.joystick.get_hat(0)

        # ========== 底盘控制逻辑 ==========
        current_twist = Twist()
        linear_y = -axes[0]
        if abs(linear_y) < self.deadzone: linear_y = 0.0
        current_twist.linear.y = linear_y * self.max_linear_speed

        linear_x1 = -axes[1]
        if abs(linear_x1) < self.deadzone: linear_x1 = 0.0
        linear_x2 = -axes[3]
        if abs(linear_x2) < self.deadzone: linear_x2 = 0.0
        current_twist.linear.x = (linear_x1 + linear_x2) * self.max_linear_speed

        angular_z = -axes[2]
        if abs(angular_z) < self.deadzone: angular_z = 0.0
        current_twist.angular.z = angular_z * self.max_angular_speed

        if not self.is_twist_equal(current_twist, self.last_twist):
            self.cmd_vel_pub.publish(current_twist)
            self.last_twist = copy.deepcopy(current_twist)

        # ========== 机械臂控制逻辑 ==========
        current_buttons = buttons
        
        if current_buttons[1] == 1:
            self.arm_joint_angles[0] = min(self.arm_joint_angles[0] + self.arm_step, self.arm_joint_limits[0][1])
            self.arm_run_time = 0
        if current_buttons[3] == 1:
            self.arm_joint_angles[0] = max(self.arm_joint_angles[0] - self.arm_step, self.arm_joint_limits[0][0])
            self.arm_run_time = 0
        
        if current_buttons[2] == 1:
            self.arm_joint_angles[1] = max(self.arm_joint_angles[1] - self.arm_step, self.arm_joint_limits[1][0])
            self.arm_run_time = 0
        if current_buttons[0] == 1:
            self.arm_joint_angles[1] = min(self.arm_joint_angles[1] + self.arm_step, self.arm_joint_limits[1][1])
            self.arm_run_time = 0

        if hat_x == 1:
            self.arm_joint_angles[2] = min(self.arm_joint_angles[2] + self.arm_step, self.arm_joint_limits[2][1])
            self.arm_run_time = 0
        if hat_x == -1:
            self.arm_joint_angles[2] = max(self.arm_joint_angles[2] - self.arm_step, self.arm_joint_limits[2][0])
            self.arm_run_time = 0
        
        if hat_y == 1:
            self.arm_joint_angles[3] = max(self.arm_joint_angles[3] - self.arm_step, self.arm_joint_limits[3][0])
            self.arm_run_time = 0
        if hat_y == -1:
            self.arm_joint_angles[3] = min(self.arm_joint_angles[3] + self.arm_step, self.arm_joint_limits[3][1])
            self.arm_run_time = 0
        
        if current_buttons[4] == 1:
            self.arm_joint_angles[4] = min(self.arm_joint_angles[4] + self.arm_step, self.arm_joint_limits[4][1])
            self.arm_run_time = 0
        if current_buttons[5] == 1:
            self.arm_joint_angles[4] = max(self.arm_joint_angles[4] - self.arm_step, self.arm_joint_limits[4][0])
            self.arm_run_time = 0
        
        if current_buttons[6] == 1:
            self.arm_joint_angles[5] = min(self.arm_joint_angles[5] + self.arm_step, self.arm_joint_limits[5][1])
            self.arm_run_time = 0
        if current_buttons[7] == 1:
            self.arm_joint_angles[5] = max(self.arm_joint_angles[5] - self.arm_step, self.arm_joint_limits[5][0])
            self.arm_run_time = 0
        
        if current_buttons[9] == 1:
            self.arm_joint_angles = [0.0,0.0,0.0,0.0,0.0,0.0]
            self.arm_run_time = 1500
            self.get_logger().info("已重置机械臂关节到初始角度")
        
        # ===== 发布机械臂指令 =====
        current_arm_data = (list(self.arm_joint_angles), self.arm_run_time)
        if not self.is_arm_data_equal(current_arm_data, self.last_arm_data):
            arm_joint_msg = JointState()
            arm_joint_msg.header.stamp = self.get_clock().now().to_msg()
            arm_joint_msg.name = [f"joint{i+1}" for i in range(6)]
            arm_joint_msg.position = [
                float(self.arm_joint_angles[0]),
                float(self.arm_joint_angles[1]),
                float(self.arm_joint_angles[2]),
                float(self.arm_joint_angles[3]),
                float(self.arm_joint_angles[4]),
                float(self.arm_joint_angles[5]),
                float(self.arm_run_time),
            ]
            self.pub_arm.publish(arm_joint_msg)
            self.last_arm_data = current_arm_data

def main(args=None):
    rclpy.init(args=args)
    node = JoyRobotControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断，节点关闭")
    finally:
        try:
            pygame.joystick.quit()
            pygame.quit()
        except:
            pass
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()