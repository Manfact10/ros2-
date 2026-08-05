#!/usr/bin/env python3
# encoding: utf-8
# 语音控制导航
import os
import json
import time
import rclpy
import threading
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import String, Int32
from xf_mic_asr_offline import voice_play
from geometry_msgs.msg import Twist, PoseStamped
from car_msg.msg import Beep

class VoiceControlNavNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.angle = None
        self.words = None
        self.running = True
        self.last_status = Twist()

        self.language = 'Chinese'

        self.clock = self.get_clock()
        self.pub_vel = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(String, '/voice_control/voice_words', self.words_callback, 1)
        self.create_subscription(Int32, '/awake_node/angle', self.angle_callback, 1)
        
        self.client = self.create_client(Trigger, '/asr_node/init_finish')
        self.client.wait_for_service()

        self.pub_vel.publish(Twist())
        self.beep_pub = self.create_publisher(Beep, '/beep_states', 1)
        self.play('wake_me')

        self.get_logger().info('唤醒口令: 小甲小甲')
        self.get_logger().info('唤醒后15秒内可以不用再唤醒')
        self.get_logger().info('控制指令: 去A点 去B点 去C点 回原点')

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def beep_open(self):
        msg = Beep()
        msg.times = 2
        msg.on_time = 0.1
        msg.off_time = 0.1
        self.beep_pub.publish(msg)

    def get_node_state(self, request, response):
        response.success = True
        return response

    def play(self, name):
        voice_play.play(name, language=self.language)

    def words_callback(self, msg):
        self.words = json.dumps(msg.data, ensure_ascii=False)[1:-1]
        if self.language == 'Chinese':
            self.words = self.words.replace(' ', '')
        self.get_logger().info('words:%s' % self.words)
        if self.words is not None and self.words not in ['唤醒成功(wake-up-success)', '休眠(Sleep)', '失败5次(Fail-5-times)',
                                                         '失败10次(Fail-10-times']:
            pass
        elif self.words == '小甲小甲':
            self.play('yes_sir')

    def angle_callback(self, msg):
        self.angle = msg.data
        self.get_logger().info('angle:%s' % self.angle)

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
                twist = Twist()
                twist.linear.x = 0.0
                twist.linear.y = 0.0
                twist.angular.z = 0.0
                self.pub_vel.publish(twist)
                self.play('nav_stop')
            else:
                self.get_logger().info('导航失败！')
            
    def main(self):
        while True:
            if self.words is not None:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = self.clock.now().to_msg()
                if self.words == '去\'A\'点' or self.words == 'go to A point':
                    self.get_logger().info('>>>>>> go a')
                    pose.pose.position.x = 1.5
                    pose.pose.position.y = 1.0
                    pose.pose.orientation.w = 1.0
                    self.play('nav_start')
                    self.navigate_to_goal(pose)
                elif self.words == '去\'B\'点' or self.words == 'go to B point':
                    self.get_logger().info('>>>>>> go b')
                    pose.pose.position.x = 1.5
                    pose.pose.position.y = -2.0
                    pose.pose.orientation.w = 1.0
                    self.play('nav_start')
                    self.navigate_to_goal(pose)
                elif self.words == '去\'C\'点' or self.words == 'go to C point':
                    self.get_logger().info('>>>>>> go c')
                    pose.pose.position.x = 0.0
                    pose.pose.position.y = -2.0
                    pose.pose.orientation.w = 1.0
                    self.play('nav_start')
                    self.navigate_to_goal(pose)
                elif self.words == '回原点' or self.words == 'go back to the start':
                    self.get_logger().info('>>>>>> go origin')
                    pose.pose.position.x = 0.0
                    pose.pose.position.y = 0.0
                    pose.pose.orientation.w = 1.0
                    self.play('nav_start')
                    self.navigate_to_goal(pose)
                self.words = None
            else:
                time.sleep(0.01)

def main():
    node = VoiceControlNavNode('voice_control_nav')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
