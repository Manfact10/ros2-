#!/usr/bin/env python3
# encoding: utf-8

from multiprocessing import Process, Queue
import cv2,time,queue,threading,rclpy,base64,os
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rclpy.executors import MultiThreadedExecutor

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from car_msg.msg import Beep

import car_vision.arm_ik_sdk as arm_ik_sdk

from rclpy.qos import qos_profile_sensor_data
from openai import OpenAI
from cv_bridge import CvBridge

VLLM_PROMPT = '''
            你作为我的机器人管家，能认真视察周围的情况，对于给出的指令，要做出贴心且人性化的回答, 不要进行反问，字数在20到40字间。
            '''

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

area_dict={ # x,y,w,z
    "出发区":[0.0,0.0,1.0,0.0],
    "动物园":[0.25, -1.70, 0.7071, -0.7071],
    "水下科研中心":[1.29, -1.64, 0.92,-0.38],
    "篮球场":[1.42,-0.33,1.0,0.0],
}

close_cv_then_pub=True

class vllm_navi_scene_understanding_node(Node):
    def __init__(self, name):
        super().__init__(name)

        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        # self.vllm_result = '''json{"object":"红色方块", "xyxy":[521, 508, 637, 683]}'''
        self.running = True
        self.bridge = CvBridge()
        self.llm_command_queue=Queue()
        self.llm_command=None

        self.Arm_controller = arm_ik_sdk.ArmControl(self)
        time.sleep(2.0)
        self.Arm_controller.set_steer([0,-1.0,2.0,1.200,0,0.801],1000)
        time.sleep(2.0)

        self.navigator=Nav2Goals()

        self.client= OpenAI(api_key=api_key, base_url=base_url)
        self.result_img_pub = self.create_publisher(Image, '/vision/result', 1)
        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1) # 发给llm控制节点让它说话
        self.pick_sub = self.create_subscription(String, '/chat_model/whichone', self.stringinfo_callback, qos_profile_sensor_data)
        self.rgb_sub=self.create_subscription(Image, '/camera/color/image_raw' , self.image_callback, 1)

        threading.Thread(target=self.process, daemon=True).start()
        print("导航场景理解初始化完成！")

    def tts_publish(self,text):
        tts_msg=String()
        tts_msg.data=text
        self.tts_text_pub.publish(tts_msg)

    def stringinfo_callback(self,msg):
        try:
            print("received pick info:", msg.data)
            llm_command = [p.strip() for p in msg.data.split(',')]
            if len(llm_command[0])>2: # 四个字起步
                self.llm_command_queue.put([llm_command[0],llm_command[1]])
            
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
            time.sleep(0.1)
            try:
                ros_image = self.image_queue.get(block=True)
                bgr_image = self.bridge.imgmsg_to_cv2(ros_image, desired_encoding='bgr8')

                if self.navigator.nav2_state == 'wait':
                    if not self.llm_command_queue.empty():
                        self.llm_command=self.llm_command_queue.get()
                        
                        ans=area_dict.get(self.llm_command[0])
                        if ans is not None:
                            goal=PoseStamped()
                            goal.header.frame_id='map'
                            goal.pose.position.x=ans[0]
                            goal.pose.position.y=ans[1]
                            goal.pose.orientation.w=ans[2]
                            goal.pose.orientation.z=ans[3]
                            self.navigator.start_navigage_goal(goal)
                
                if self.navigator.nav2_state == 'sent':
                    self.navigator.check_navigate_status()

                if self.navigator.nav2_state == 'success':
                    time.sleep(1.0)

                    user_command=self.llm_command[1]
                    print("Processing user command:", user_command)
                    self.vllm_result = self.parse_command(user_command, bgr_image)
                    cv2.imshow('shunkan', bgr_image)
                    self.get_logger().info(f'VLLM结果: {self.vllm_result}')
                    self.navigator.nav2_state='wait'
                    self.tts_publish(self.vllm_result)
                    time.sleep(8.0)
                    
                if not close_cv_then_pub:
                    cv2.imshow('image', bgr_image)
                else:
                    self.result_img_pub.publish(self.bridge.cv2_to_imgmsg(bgr_image, "bgr8"))

                key = cv2.waitKey(1)
                if key == ord('q') or key == 27:  # 按q或者esc退出
                    self.running = False
                elif key == ord('p'):  # 按p进行一次VLLM识别
                    user_command = "请告诉我图中的物体及其颜色。"
                    vllm_output = self.parse_command(user_command, bgr_image)
                    self.get_logger().info(f'VLLM输出: {vllm_output}')
                    cv2.imshow('shunkan', bgr_image)
                    self.tts_publish(vllm_output)

            except Exception as e:
                self.get_logger().error(f'图像处理错误: {e}')

    def image_callback(self, ros_image):
        if self.image_queue.full():
            self.image_queue.get()  # Discard the oldest frame
        self.image_queue.put(ros_image)

class Nav2Goals(Node):
    def __init__(self):
        super().__init__("nav2_goals_node")  # 节点名称可自定义
        self.nav2_state = 'wait'
        self.goal_state = 1
        self.navigator = BasicNavigator()
        self.beep_pub = self.create_publisher(Beep, '/beep_states', 1)

    def beep_open(self):
        msg = Beep()
        msg.times = 1
        msg.on_time = 0.3
        msg.off_time = 0.1
        self.beep_pub.publish(msg)
    
    def start_navigage_goal(self, goal):
        if goal is not None:
            self.get_logger().info(f'发送目标: {goal.pose.position.x}, {goal.pose.position.y}')

            self.navigator.goToPose(goal)
            self.nav2_state='sent'
        else:  
            self.get_logger().error('目标为空！')

    def check_navigate_status(self):
        if self.navigator.isTaskComplete():
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info('导航成功！')
                self.nav2_state = 'success'
                self.beep_open()
            else:
                self.get_logger().info('导航失败！')
                self.nav2_state = 'wait'
        else:
            feedback = self.navigator.getFeedback()
            # self.get_logger().info(f'剩余距离: {feedback.distance_remaining:.2f} 米')

def main():
    rclpy.init()
    node = vllm_navi_scene_understanding_node('vllm_navi_scene_understanding_node')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
