#!/usr/bin/env python3
# encoding: utf-8
import os
import time
import sys
import cv2
import json
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image as RosImage
from cv_bridge import CvBridge
import numpy as np
from std_msgs.msg import String
import car_vision.pid as pid
from xf_mic_asr_offline import voice_play

color_ranges = {
    "RED": [[0, 140, 140], [150, 255, 255]],
    "GREEN": [[40-5, 60-5, 140-5], [203, 140, 170]],
    "BLUE": [[10, 100, 50], [180, 180, 110]]
}

lower_color = np.array([0, 140, 140])
upper_color = np.array([150, 255, 255])


class ColorTrackNode(Node):
    def __init__(self,name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)
        
        self.cv_bridge = CvBridge()
        self.nowtime=time.time()
        # 初始化参数
        self.z_dis = 0.0
        self.x_dis = 0.0
        self.center = [0, 0]
        self.running = False
        self.pid_x = pid.PID(0.1, 0.0, 0.0)
        self.pid_z = pid.PID(0.1, 0.0, 0.02)
                          
        # 创建发布者和订阅者
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.image_sub = self.create_subscription(
            RosImage,
            '/camera/color/image_raw',
            self.camera_callback,
            10,
            callback_group=ReentrantCallbackGroup()
        )
        self.language = 'Chinese'
        timer_cb_group = ReentrantCallbackGroup()
        self.create_subscription(String, '/asr_node/voice_words', self.words_callback, 1, callback_group=timer_cb_group)
        self.client = self.create_client(Trigger, '/asr_node/init_finish')
        self.client.wait_for_service()
        self.timer = self.create_timer(0.0, self.init_process, callback_group=timer_cb_group)

    def init_process(self):
        self.timer.cancel()
        self.play('wake_me')
        self.get_logger().info('唤醒口令: 小甲小甲')
        self.get_logger().info('唤醒后15秒内可以不用再唤醒')
        self.get_logger().info('控制指令: 追踪红色 追踪绿色 追踪蓝色 停止追踪')
        self.get_logger().info('忘记指令可以使用\'指令名单\'列出指令')
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def play(self, name):
        voice_play.play(name, language=self.language)

    def send_request(self, client, msg):
        future = client.call_async(msg)
        while rclpy.ok():
            if future.done() and future.result():
                return future.result()

    def words_callback(self, msg):
        global lower_color, upper_color 
        words = json.dumps(msg.data, ensure_ascii=False)[1:-1]
        if self.language == 'Chinese':
            words = words.replace(' ', '')
        self.get_logger().info('words: %s'%words)
        if words is not None and words not in ['唤醒成功(wake-up-success)', '休眠(Sleep)', '失败5次(Fail-5-times)',
                                               '失败10次(Fail-10-times']:
            if words == '小甲小甲':
                self.get_logger().info('在的,主人')
                self.play('yes_sir')
            elif words == '指令名单':
                self.get_logger().info('控制指令:追踪红色 追踪绿色 追踪蓝色 停止追踪')
                self.play('command_list_color_tracking')
                self.nowtime=time.time()+1.0

            if time.time()-self.nowtime > 4.0: # 防止自我触发
                if words == '追踪红色':
                    lower_color=np.array(color_ranges['RED'][0])
                    upper_color=np.array(color_ranges['RED'][1])
                    self.play('start_track')     
                    self.get_logger().info('追踪红色')
                    self.nowtime=time.time()
                elif words == '追踪绿色':
                    lower_color=np.array(color_ranges['GREEN'][0])
                    upper_color=np.array(color_ranges['GREEN'][1])
                    self.play('start_track')
                    self.get_logger().info('追踪绿色')
                    self.nowtime=time.time()
                elif words == '追踪蓝色':
                    lower_color=np.array(color_ranges['BLUE'][0])
                    upper_color=np.array(color_ranges['BLUE'][1])
                    self.play('start_track')
                    self.get_logger().info('追踪蓝色')
                    self.nowtime=time.time()
                elif words == '停止追踪':
                    lower_color=np.array([0,0,0])
                    upper_color=np.array([0,0,0])
                    self.play('stop_track')
                    self.get_logger().info('停止追踪')
                    self.nowtime=time.time()

          
    def camera_callback(self, msg):
        global lower_color, upper_color
        twist = Twist()
        
        try:
            rgb_image = self.cv_bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'图像转换错误: {e}')
            return

        hsv = cv2.cvtColor(rgb_image, cv2.COLOR_BGR2LAB)
        mask = cv2.inRange(hsv, lower_color, upper_color)
        
        # 图像处理
        kernel = np.ones((3,3), np.uint8)
        mask = cv2.erode(mask, kernel, iterations=1)
        mask = cv2.dilate(mask, kernel, iterations=2)

        # 寻找轮廓
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        max_contour = max(contours, key=cv2.contourArea) if contours else None

        if max_contour is not None:
            area = cv2.contourArea(max_contour)
            if area > 1000:
                (center_x, center_y), radius = cv2.minEnclosingCircle(max_contour)
                self.center = [center_x, center_y]
                self.running = True

                # 绘制检测结果
                cv2.circle(rgb_image, (int(center_x), int(center_y)), int(radius), (0x55, 0x55, 0x55), 2)
                
                # PID控制
                self.pid_control(rgb_image.shape, center_x, center_y)
                twist.linear.x = self.x_dis
                twist.angular.z = self.z_dis
                self.cmd_vel_pub.publish(twist)
                return

        # 无检测结果时停止
        self.running = False
        self.cmd_vel_pub.publish(Twist())
        
        # 显示结果
        rgb_image = cv2.resize(rgb_image, (320, 240))
        cv2.imshow("Tracking View", rgb_image)
        cv2.waitKey(1)

    def pid_control(self, img_shape, center_x, center_y):
        # X轴控制（纵向距离）
        center_y_ratio = center_y / img_shape[0]
        if abs(center_y_ratio - 0.7) > 0.02:
            self.pid_x.SetPoint = 0.7
            self.pid_x.update(center_y_ratio)
            self.x_dis = np.clip(self.pid_x.output, -0.12, 0.12)
        else:
            self.pid_x.clear()
            self.x_dis = 0.0

        # Z轴控制（横向位置）
        center_x_ratio = center_x / img_shape[1]
        if abs(center_x_ratio - 0.5) > 0.02:
            self.pid_z.SetPoint = 0.5
            self.pid_z.update(center_x_ratio)
            self.z_dis = np.clip(self.pid_z.output, -0.8, 0.8)
        else:
            self.pid_z.clear()
            self.z_dis = 0.0

def main():
    node = ColorTrackNode('voice_control_color_track')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
 
if __name__ == "__main__":
    main()

