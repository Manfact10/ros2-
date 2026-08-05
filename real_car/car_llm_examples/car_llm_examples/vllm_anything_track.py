#!/usr/bin/env python3
# encoding: utf-8

from multiprocessing import Process, Queue
import cv2,json,time,queue,threading,rclpy,base64,message_filters,re,os
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.executors import MultiThreadedExecutor

import car_vision.arm_ik_sdk as arm_ik_sdk

from rclpy.qos import qos_profile_sensor_data
from car_llm_examples.nanotrack import ObjectTracker
from openai import OpenAI

VLLM_PROMPT = '''
        你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
        ## 1. 理解用户指令
        我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
        ## 2. 理解图片
        我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标, **不要输出没有提及到的物体**
        【特别注意】： 要深刻理解物体的方位关系
        ## 输出格式（请仅输出以下内容，不要说任何多余的话)
        {
            "object": name,
            "xyxy": [xmin, ymin, xmax, ymax]
        }
        '''

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

close_cv_then_pub=False

class vllm_anything_track_node(Node):
    def __init__(self, name):
        super().__init__(name)

        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        # self.vllm_result = '''{"object":"黄色方块", "xyxy":[305, 282, 369, 368]}'''  # '''json{"object":"黄色方块", "xyxy":[521, 508, 637, 683]}'''
        self.running = True
        self.user_command_queue=Queue()
        self.data = []
        self.start_track = False
        self.model="qwen3-vl-plus"
        self.bridge = CvBridge()

        # 定义 PID 参数
        # 0.07, 0, 0.001
        self.pid_params = {
            'kp1': 0.01, 'ki1': 0.0, 'kd1': 0.00,
            'kp2': 0.002, 'ki2': 0.0, 'kd2': 0.0,
        }

        self.track = ObjectTracker(use_mouse=False, automatic=True, log=self.get_logger())

        self.Arm_controller = arm_ik_sdk.ArmControl(self)
        time.sleep(2.0)
        self.Arm_controller.set_steer([0,-1.0,2.0,1.200,0,0.801],1000)
        time.sleep(2.0)

        self.client= OpenAI(api_key=api_key, base_url=base_url)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)  # 底盘控制
        self.result_img_pub = self.create_publisher(Image, '/vision/result', 1)  # 结果发布
        self.tts_text_pub = self.create_publisher(String, '/tts_node/tts_text', 1)
        self.pick_sub = self.create_subscription(String, '/chat_model/whichone', self.stringinfo_callback, qos_profile_sensor_data)

        image_sub = message_filters.Subscriber(self, Image, '/camera/color/image_raw')
        depth_sub = message_filters.Subscriber(self, Image, '/camera/depth/image_raw')

        # 同步时间戳, 时间允许有误差在0.03s
        sync = message_filters.ApproximateTimeSynchronizer([depth_sub, image_sub], 3, 0.02)
        sync.registerCallback(self.multi_callback)

        threading.Thread(target=self.process, daemon=True).start()

    def tts_publish(self,text):
        tts_msg=String()
        tts_msg.data=text
        self.tts_text_pub.publish(tts_msg)

    def stringinfo_callback(self,msg):
        try:
            print("received pick info:", msg.data)
            user_command = [p.strip() for p in msg.data.split(',')]
            if len(user_command[0])>3: # 四个字起步
                self.user_command_queue.put(user_command[0])
            
        except Exception as e:
            self.get_logger().error(f'解析搬运指令错误: {e}')

    def parse_command(self,user_command,image):
        ret, buf = cv2.imencode('.jpg', image)
        if not ret:
            raise ValueError("无法编码图像为JPEG格式")
        base64_str = base64.b64encode(buf).decode('utf-8')
        image_data_url = f"data:image/jpeg;base64,{base64_str}"

        response = self.client.chat.completions.create(
            model=self.model, # "qwen-vl-plus输出绝对值坐标，qwen3-vl-plus输出0-999百分比相对值坐标"
            messages=[
                {"role": "system", "content": VLLM_PROMPT},
                {"role": "user","content": [
                    {"type": "image_url",
                    "image_url": {"url": image_data_url}},
                    {"type": "text", "text": user_command},
                ]}
            ]
        )
        message = response.choices[0].message
        return message.content

    def process(self):
        box = ''

        while self.running:
            bgr_image, depth_image = self.image_queue.get(block=True)
            try:
                if not self.user_command_queue.empty():
                    user_command = self.user_command_queue.get()
                    self.get_logger().info(f'收到用户指令: {user_command}')
                    try:
                        self.vllm_result = self.parse_command(user_command,bgr_image)
                    except Exception as e:
                        self.get_logger().error(f'VLLM识别出错: {e}')
                        self.vllm_result = ''

                if self.vllm_result:
                    try:
                        self.get_logger().info(f"原始VLLM字符串: >>>{self.vllm_result}<<<")
                        cleaned = re.sub(r"```json|```", "", self.vllm_result).strip()
                        match = re.search(r"{.*}", cleaned, re.DOTALL)
                        if not match:
                            raise ValueError("未匹配到 JSON 结构")                        

                        data = json.loads(match.group())
                        box = data['xyxy']
                        img_h, img_w = bgr_image.shape[:2]

                        if self.model=="qwen3-vl-plus":
                            box = [int(box[0]*img_w/1000), int(box[1]*img_h/1000), int(box[2]*img_w/1000), int(box[3]*img_h/1000)]
                        elif self.model=="qwen-vl-plus":
                            box = [int(box[0]), int(box[1]), int(box[2]), int(box[3])]

                        bgr_image=cv2.rectangle(bgr_image, (box[0],box[1]), (box[2],box[3]), [255,255,255], thickness=1, lineType=cv2.LINE_8, shift=0)
                        box = [box[0], box[1], box[2] - box[0], box[3] - box[1]]
                        if not close_cv_then_pub:
                            cv2.imshow('rect', bgr_image)
                        self.track.set_track_target(box, bgr_image)
                        self.start_track = True
                    except Exception as e:
                        self.get_logger().error(f'解析VLLM结果错误: {e}')

                    self.vllm_result = ''

                if self.start_track:
                    self.data = self.track.track(bgr_image, depth_image)
                    bgr_image = self.data[-1]
                    twist = Twist()
                    twist.linear.x, twist.angular.z = self.data[0], self.data[1]
                    # print("linear.x:", twist.linear.x, " angular.z:", twist.angular.z)
                    self.cmd_pub.publish(twist)
                
                if not close_cv_then_pub:
                    cv2.imshow('image', bgr_image)
                else:
                    self.result_img_pub.publish(self.bridge.cv2_to_imgmsg(bgr_image, "bgr8"))

                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:  # 按q或者esc退出
                    self.cmd_pub.publish(Twist())
                    self.running = False
            except Exception as e:
                self.get_logger().error(f'处理图像出错: {e}')

    def multi_callback(self, depth_image, ros_image):
        try:
            bgr_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='bgr8')
            depth_image = self.bridge.imgmsg_to_cv2(depth_image, '16UC1')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return
        if self.image_queue.full():
            self.image_queue.get()  # Discard the oldest frame
        self.image_queue.put([bgr_image, depth_image])

def main():
    rclpy.init()
    node = vllm_anything_track_node('vllm_anything_track_node')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
