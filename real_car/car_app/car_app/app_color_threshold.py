import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
from std_msgs.msg import Int32MultiArray
# 导入 SetInt32 用于模式切换
from interfaces.srv import SetInt64
from std_srvs.srv import Trigger

class ColorThresholdNode(Node):
    def __init__(self):
        super().__init__('color_threshold_node')
        
        # 0: RGB, 1: HSV, 2: LAB
        self.color_mode = 0 
        self.min_val = np.array([0, 0, 0])
        self.max_val = np.array([0, 0, 0])
        
        self.bridge = CvBridge()
        
        self.image_sub_d = None
        self.image_sub = None
        self.threshold_sub = None
            
        self.publisher = self.create_publisher(Image, '/color_threshold/image_result', 10)
        
        # 服务定义
        self.enter_srv = self.create_service(Trigger, 'color_threshold/enter', self.enter_srv_callback)
        self.exit_srv = self.create_service(Trigger, 'color_threshold/exit', self.exit_srv_callback)
        
        # 修改为 SetInt32 类型
        self.set_mode_srv = self.create_service(SetInt64, 'color_threshold/set_mode', self.set_mode_callback)
        
        self.get_logger().info("颜色阈值调节节点已启动 | 默认模式: RGB")

    def set_mode_callback(self, request, response):
        """
        request.data: 0=RGB, 1=HSV, 2=LAB
        """
        if request.data in [0, 1, 2]:
            self.color_mode = request.data
            modes = {0: "RGB", 1: "HSV", 2: "LAB"}
            mode_name = modes[self.color_mode]
            
            self.get_logger().info(f'\033[1;32m切换至模式: {mode_name}\033[0m')
            response.success = True
            response.message = f"Successfully set to {mode_name} mode"
        else:
            self.get_logger().warn(f"无效的模式请求: {request.data}. 请使用 0(RGB), 1(HSV), 或 2(LAB)")
            response.success = False
            response.message = "Invalid mode: Use 0, 1, or 2"
        return response

    def image_callback(self, msg):
        # 1. 转换 ROS 图像为 OpenCV 图像
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        
        # 2. 根据模式转换颜色空间
        if self.color_mode == 0:    # RGB (OpenCV 默认为 BGR)
            converted_img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2RGB)
        elif self.color_mode == 1:  # HSV
            converted_img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2HSV)
        elif self.color_mode == 2:  # LAB
            converted_img = cv2.cvtColor(cv_img, cv2.COLOR_BGR2LAB)
        else:
            converted_img = cv_img # 降级处理
            
        # 3. 应用阈值过滤
        mask = cv2.inRange(converted_img, self.min_val, self.max_val)
        
        # 4. 发布结果
        mask_msg = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
        self.publisher.publish(mask_msg)

    # --- 以下保持原样 ---
    def enter_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mcolor threshold enter\033[0m')
        if self.image_sub_d is None:
            self.image_sub_d = self.create_subscription(Image, '/camera/color/image_raw', self.image_callback, 1)
        if self.image_sub is None:
            self.image_sub = self.create_subscription(Image, '/usb_cam/image_raw', self.image_callback, 1)
        if self.threshold_sub is None:
            self.threshold_sub = self.create_subscription(Int32MultiArray, '/color_threshold/set_range', self.threshold_callback, 1)
        response.success = True
        response.message = "enter"
        return response

    def exit_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32mcolor threshold exit\033[0m')
        if self.image_sub_d is not None:
            self.destroy_subscription(self.image_sub_d)
            self.image_sub_d = None
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
        response.success = True
        response.message = "exit"
        return response 

    def threshold_callback(self, msg):
        if len(msg.data) == 6:
            self.min_val = np.array(msg.data[0:3])
            self.max_val = np.array(msg.data[3:6])
            self.get_logger().info(f"更新阈值 -> Min: {self.min_val}, Max: {self.max_val}")

def main(args=None):
    rclpy.init(args=args)
    node = ColorThresholdNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()