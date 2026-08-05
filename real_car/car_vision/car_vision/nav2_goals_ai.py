import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String
from car_msg.msg import Beep
import time

class Nav2Goals(Node):
    def __init__(self):
        super().__init__('nav2_pick')
        self.nav2_state = 'wait'
        self.goal_state = 1
        self.navigator = BasicNavigator()
        self.beep_pub = self.create_publisher(Beep, '/beep_states', 1)
        self.timer = self.create_timer(1.0, self.main)  # 创建一个每秒触发的定时器

    def beep_open(self):
        msg = Beep()
        msg.times = 1
        msg.on_time = 0.3
        msg.off_time = 0.1
        self.beep_pub.publish(msg)

    def navigate_to_goal(self, goal):
        if goal is not None:
            self.get_logger().info(f'发送目标: {goal.pose.position.x}, {goal.pose.position.y}')
            self.navigator.goToPose(goal)
            while not self.navigator.isTaskComplete():
                feedback = self.navigator.getFeedback()
                # self.get_logger().info(f'剩余距离: {feedback.distance_remaining:.2f} 米')
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info('导航成功！')
                self.beep_open()
                time.sleep(3.0)
                self.nav2_state = 'success'
            else:
                self.get_logger().info('导航失败！')
        else:
            self.get_logger().error('目标为空！')
# [1.04, 0.62, 0.7071, 0.7071],[1.14, 0.45, -0.93, 0.38],[0.33, 0.05, -0.996, 0.086],[0.44, 0.82, 1.0, 0.0],[0.36, 1.10, 0.92, 0.38],[0.21, 0.0, -0.861, 0.507]
    def main(self):
        if self.nav2_state == 'wait':
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            if self.goal_state == 1:
                self.get_logger().info('>>>>>> go a')
                pose.pose.position.x = 1.00
                pose.pose.position.y = 0.62 # 0.62
                pose.pose.orientation.w = 0.7071
                pose.pose.orientation.z = 0.7071
                self.navigate_to_goal(pose)
            elif self.goal_state == 2:
                self.get_logger().info('>>>>>> go b')
                pose.pose.position.x = 1.46
                pose.pose.position.y = 0.55
                pose.pose.orientation.w = 0.38
                pose.pose.orientation.z = -0.93
                self.navigate_to_goal(pose)
            elif self.goal_state == 3:
                self.get_logger().info('>>>>>> go c')
                pose.pose.position.x = 0.33
                pose.pose.position.y = 0.05
                pose.pose.orientation.w = 0.38
                pose.pose.orientation.z = -0.92
                self.navigate_to_goal(pose)
            # elif self.goal_state == 4:
            #     self.get_logger().info('>>>>>> go d')
            #     pose.pose.position.x = 0.38
            #     pose.pose.position.y = 0.77
            #     pose.pose.orientation.w = 0.0
            #     pose.pose.orientation.z = 1.0
            #     self.navigate_to_goal(pose)
            elif self.goal_state == 4:
                self.get_logger().info('>>>>>> go e')
                pose.pose.position.x = 0.16 # 0.19
                pose.pose.position.y = 0.95 # 0.92
                pose.pose.orientation.w = 0.38
                pose.pose.orientation.z = 0.92
                self.navigate_to_goal(pose)
            elif self.goal_state == 5:
                self.get_logger().info('>>>>>> go f')
                pose.pose.position.x = 0.26
                pose.pose.position.y = 0.0
                pose.pose.orientation.w = 0.507
                pose.pose.orientation.z = -0.861
                self.navigate_to_goal(pose)



            # elif self.goal_state == 7:
            #     self.get_logger().info('>>>>>> go e')
            #     pose.pose.position.x = 0.0
            #     pose.pose.position.y = 0.0
            #     pose.pose.orientation.w = 1.0
            #     pose.pose.orientation.z = 0.0
            #     self.navigate_to_goal(pose)
            # elif self.goal_state == 8:
            #     self.get_logger().info('>>>>>> go f')
            #     pose.pose.position.x = 0.0
            #     pose.pose.position.y = 0.0
            #     pose.pose.orientation.w = 1.0
            #     self.navigate_to_goal(pose)
        elif self.nav2_state == 'success':
            self.goal_state += 1
            self.nav2_state = 'wait'

def main(args=None):
    rclpy.init(args=args)
    node = Nav2Goals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node stopped by user.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
