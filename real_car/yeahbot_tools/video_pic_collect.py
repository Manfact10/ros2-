#!/usr/bin/env python3
# 图片收集 - ROS2版本
import os
import cv2
import rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge  # ROS2中必须使用cv_bridge转换图像格式

class PictureCollectorNode(Node):
    def __init__(self):
        super().__init__("picture_node")  # ROS2节点初始化

        # 创建保存文件夹
        self.save_folder = 'traffic_signs'
        if not os.path.exists(self.save_folder):
            os.makedirs(self.save_folder)
            self.get_logger().info(f"创建保存文件夹: {self.save_folder}")

        # 初始化图片编号
        self.image_counter = 0

        # 初始化CVBridge（ROS2图像格式转换必需）
        self.bridge = CvBridge()

        # ROS2订阅者（配置QoS，适配不同场景）
        self.image_sub = self.create_subscription(Image,'/camera/color/image_raw',self.image_callback,1)

        # 视频录制相关标志
        self.video_start_flag = False
        self.video_file_created = False
        self.out = None  # 视频写入对象

        self.get_logger().info("图片收集节点已启动！")
        self.get_logger().info("操作说明：")
        self.get_logger().info("  s键：保存当前图片")
        self.get_logger().info("  g键：开始录制视频")
        self.get_logger().info("  p键：暂停录制视频")
        self.get_logger().info("  q键：退出程序并保存视频")

    def image_callback(self, ros_image):
        try:
            # ROS2 Image -> OpenCV BGR格式（使用cv_bridge，ROS2推荐方式）
            rgb_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='rgb8')
            bgr_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
        except Exception as e:
            self.get_logger().error(f"图像格式转换失败: {str(e)}")
            return

        img_height, img_width = bgr_image.shape[:2]

        # 录制视频（如果已开始）
        if self.video_start_flag and self.out.isOpened():
            self.out.write(bgr_image)

        # 显示图像（缩小为原来的1/2）
        show_image = cv2.resize(bgr_image, (int(img_width/2), int(img_height/2)))
        cv2.imshow('Image Collector', show_image)

        # 按键处理
        key = cv2.waitKey(1) & 0xFF  # 处理按键，0xFF确保跨平台兼容性
        if key == ord('s'):
            # 保存图片
            image_path = os.path.join(self.save_folder, f'{self.save_folder}_{self.image_counter:04d}.png')
            cv2.imwrite(image_path, bgr_image)
            self.get_logger().info(f"图片已保存: {image_path} (序号: {self.image_counter})")
            self.image_counter += 1
        elif key == ord('g'):
            # 创建视频写入对象（只创建一次）
            if not self.video_file_created:
                # 获取图像实际尺寸（避免固定640x480导致拉伸）
                
                self.fourcc = cv2.VideoWriter_fourcc(*'XVID')
                self.out = cv2.VideoWriter('output2.avi', self.fourcc, 20.0, (img_width, img_height))
                self.video_file_created = True
                self.get_logger().info(f"视频文件已创建，分辨率: {img_width}x{img_height}")

            if not self.video_start_flag:
                self.video_start_flag = True
                self.get_logger().info("开始录制视频...")
        elif key == ord('p'):
            if self.video_start_flag:
                self.video_start_flag = False
                self.get_logger().info("暂停录制视频")
        elif key == ord('q'):
            # 退出程序，释放资源
            self.cleanup()
            rclpy.shutdown()

    def cleanup(self):
        """资源释放函数"""
        self.get_logger().info("正在释放资源...")
        # 释放视频写入对象
        if self.out is not None and self.out.isOpened():
            self.out.release()
            self.get_logger().info("视频文件已保存")
        # 关闭所有OpenCV窗口
        cv2.destroyAllWindows()
        self.get_logger().info("程序正常退出")

def main(args=None):
    # ROS2初始化
    rclpy.init(args=args)
    
    # 创建节点实例
    picture_node = PictureCollectorNode()
    
    # 运行节点（ROS2的spin循环）
    try:
        rclpy.spin(picture_node)
    except KeyboardInterrupt:
        # 捕获Ctrl+C，执行清理
        picture_node.get_logger().info("收到退出信号，正在清理...")
        picture_node.cleanup()
    finally:
        # 销毁节点
        picture_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()
