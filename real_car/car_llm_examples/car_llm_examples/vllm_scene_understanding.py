#!/usr/bin/env python3
# encoding: utf-8

from multiprocessing import Process, Queue
import cv2,queue,threading,rclpy,base64,time,os
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.executors import MultiThreadedExecutor

from rclpy.qos import qos_profile_sensor_data
from openai import OpenAI
from cv_bridge import CvBridge

import car_vision.arm_ik_sdk as arm_ik_sdk

VLLM_PROMPT = '''
        你作为我的机器人管家，能认真视察周围的情况，对于给出的指令，要做出贴心且人性化的回答, 不要进行反问，字数在20到40字间。
        '''

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

close_cv_then_pub=False

class vllm_scene_understanding_node(Node):
    def __init__(self, name):
        super().__init__(name)

        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        self.running = True

        self.user_command_queue=Queue()
        self.bridge = CvBridge()

        self.Arm_controller = arm_ik_sdk.ArmControl(self)
        time.sleep(2.0)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.0,0,0.8])
        time.sleep(2.0)

        self.client= OpenAI(api_key=api_key, base_url=base_url)

        self.result_img_pub = self.create_publisher(Image, '/vision/result', 1)
        self.tts_text_pub = self.create_publisher(String, '/tts_node/tts_text', 1)
        self.pick_sub = self.create_subscription(String, '/chat_model/whichone', self.stringinfo_callback, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/color/image_raw' , self.image_callback, 1)

        threading.Thread(target=self.process, daemon=True).start()
        self.get_logger().info(f'场景理解初始化成功！')

    def tts_publish(self,text):
        tts_msg=String()
        tts_msg.data=text
        self.tts_text_pub.publish(tts_msg)

    def stringinfo_callback(self,msg):
        try:
            print("received pick info:", msg.data)
            user_command = [p.strip() for p in msg.data.split(',')]
            if len(user_command[1])>3: # 四个字起步
                self.user_command_queue.put(user_command[1])
            
        except Exception as e:
            self.get_logger().error(f'解析搬运指令错误: {e}')

    def parse_command(self,user_command,image):
        ret, buf = cv2.imencode('.jpg', image)
        if not ret:
            raise ValueError("无法编码图像为JPEG格式")
        base64_str = base64.b64encode(buf).decode('utf-8')
        image_data_url = f"data:image/jpeg;base64,{base64_str}"

        response = self.client.chat.completions.create(
            model="qwen3-vl-plus",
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
        while self.running:
            ros_bgr_image = self.image_queue.get(block=True)
            try:
                bgr_image = ros_bgr_image
                if not self.user_command_queue.empty():
                    user_command=self.user_command_queue.get()
                    print("Processing user command:", user_command)
                    self.vllm_result = self.parse_command(user_command, bgr_image)
                    cv2.imshow('shunkan', bgr_image)
                    self.get_logger().info(f'VLLM结果: {self.vllm_result}')
                    self.tts_publish(self.vllm_result)

                if not close_cv_then_pub:
                    cv2.imshow('image', bgr_image)
                else:
                    self.result_img_pub.publish(self.bridge.cv2_to_imgmsg(bgr_image, "bgr8"))

                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:  # 按q或者esc退出
                    self.running = False
                elif key == ord('p'):  # 按p进行一次VLLM识别
                    self.vllm_result = self.parse_command("帮我看看场景里面有什么,每一项都要列出来", bgr_image)
                    cv2.imshow('shunkan', bgr_image)
                    self.tts_publish(self.vllm_result)
                    self.get_logger().info(f'VLLM结果: {self.vllm_result}')
            except Exception as e:
                self.get_logger().error(f'图像处理错误: {e}')

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')

            return
        if self.image_queue.full():
            self.image_queue.get()  # Discard the oldest frame
        self.image_queue.put(cv_image)

def main():
    rclpy.init()
    node = vllm_scene_understanding_node('vllm_scene_understanding_node')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
