#!/usr/bin/env python3
# encoding: utf-8

from multiprocessing import Process, Queue
import cv2,json,time,math,queue,threading,rclpy,base64,message_filters,re,os
import numpy as np
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from message_filters import ApproximateTimeSynchronizer
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from car_msg.msg import Beep
from car_msg.msg import PoseWithRollAndColor,PoseWithRollAndColorArray

import car_vision.arm_ik_sdk as arm_ik_sdk
from car_vision.arm_ik_sdk import matrix_hand_to_cam
from car_vision.transform import xyz_quat_to_mat, xyz_euler_to_mat, mat_to_xyz_euler, depth_pixel_to_camera, box_center, extristric_plane_shift, pixels_to_world

from rclpy.qos import qos_profile_sensor_data
from openai import OpenAI
from cv_bridge import CvBridge

VLLM_catch_PROMPT = '''
        你作为图像识别专家，你的能力是将用户发来的图片进行目标检测精准定位，并按「输出格式」进行最后结果的输出。
        ## 1. 理解用户指令
        我会给你一句话，你需要根据我的话做出最佳决策，从做出的决策中提取「物体名称」, **object对应的name要用英文表示**, **不要输出没有提及到的物体**
        ## 2. 理解图片
        我会给你一张图, 从这张图中找到「物体名称」对应物体的左上角和右下角的像素坐标, **不要输出没有提及到的物体，如果没有发现要求的物体那么不输出**
        【特别注意】： 要深刻理解物体的方位关系
        ## 输出格式（请仅输出以下内容，不要说任何多余的话，如果有多个指令，输出多个对应格式)
        {
            "mode": mode, #pick抓取模型,put放置模式 
            "color": color_name, # RED,GREEN,BLUE
            "xyxy": [xmin, ymin, xmax, ymax]
        }
        '''

VLLM_scene_PROMPT = '''
            你作为我的机器人管家，能认真视察周围的情况，对于给出的指令，要做出贴心且人性化的回答, 不要进行反问，字数在20到40字间。
            '''

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

area_dict={ # x,y,w,z
    "家":[0.0,0.0,1.0,0.0],
    "垃圾场":[1.77,0.7,1.0,0.0],
    "水果店":[2.0,-2.0,0.7071, -0.7071],
    "快递站":[0.0,-2.0,0.0,1.0],
}

class vllm_all_in_one_node(Node):
    def __init__(self, name):
        super().__init__(name)

        self.image_queue = queue.Queue(maxsize=2)
        self.vllm_result = ''
        # self.vllm_result = '''json{"object":"红色方块", "xyxy":[521, 508, 637, 683]}'''
        self.running = True
        self.moving = False
        self.info_msg=None
        self.bridge = CvBridge()
        self.llm_command_queue=Queue()
        self.llm_command=None
        self.detect_times=0
        self.last_pitch_yaw = (0, 0)
        self.need_return_origin=False

        self.task_order=1
        self.task1_sent=False
        self.task2_start_pick=False
        self.task3_start_check=False
        self.task4_start_check=False
        self.task5_start_pick=False
        self.task6_start_put=False
                        # 不使用
        self.targets = [[0,0,1.0,0,False],
                        [1.00, 0.55, 0.7071, 0.7071,True],[1.00, 0.76, 0.7071, 0.7071,False],[1.46, 0.55, 0.38, -0.93,False],
                        [0.33, 0.05, 0.38, -0.92,False],[0.20,-0.10,0.38,0.92,True],[0.16, 0.95, 0.38, 0.92,False],[0.90,0.66,0.0,1.0,True],[0.26, 0.0, 0.507, -0.861,False]]

        self.model="qwen3-vl-plus"

        self.tracker = ColorFinder()

        self.Arm_controller = arm_ik_sdk.ArmControl(self)
        time.sleep(1.0)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.3,0,0.8])
        time.sleep(3.0)
        self.Arm_controller.move_arm([0.14,0.0,0.09],70.0,duration=500)
        time.sleep(1.0)

        self.navigator=Nav2Goals()

        self.client= OpenAI(api_key=api_key, base_url=base_url)
        
        cb_group = ReentrantCallbackGroup()
        self.rgb_sub = message_filters.Subscriber(self, RosImage, '/camera/color/image_raw', callback_group=cb_group)
        self.depth_sub = message_filters.Subscriber(self, RosImage, '/camera/depth/image_raw', callback_group=cb_group)
        self.info_sub = self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.caminfo_callback, qos_profile_sensor_data)

        # 时间同步（参数与ROS1一致：队列大小2，时间误差0.03s）
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 2, 0.03)
        self.sync.registerCallback(self.multi_callback)  # ROS2用小写register_callback

        self.tts_text_pub = self.create_publisher(String, 'tts_node/tts_text', 1) # 发给llm控制节点让它说话
        self.pick_sub = self.create_subscription(String, '/chat_model/whichone', self.stringinfo_callback, qos_profile_sensor_data)

        threading.Thread(target=self.process, daemon=True).start()

    def multi_callback(self,ros_image,depth_image):
        if self.image_queue.full():
            self.image_queue.get()  # Discard the oldest frame
        self.image_queue.put([ros_image, depth_image])

    def caminfo_callback(self, info_msg):
        if self.info_msg is None:
            self.info_msg=info_msg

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

    def get_endpoint(self):
        endpoint = self.Arm_controller.get_current_pose()
        return xyz_quat_to_mat([
            endpoint.position.x,
            endpoint.position.y,
            endpoint.position.z
        ], [
            endpoint.orientation.w,
            endpoint.orientation.x,
            endpoint.orientation.y,
            endpoint.orientation.z
        ])

    def parse_command(self,user_command,image,prompt):
        ret, buf = cv2.imencode('.jpg', image)
        if not ret:
            raise ValueError("无法编码图像为JPEG格式")
        base64_str = base64.b64encode(buf).decode('utf-8')
        image_data_url = f"data:image/jpeg;base64,{base64_str}"

        response = self.client.chat.completions.create(
            model="qwen3-vl-plus",
            messages=[
                {"role": "system", "content": prompt},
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
                if self.moving==False:
                    # self.navigator.nav2_state='success'

                    if self.navigator.nav2_state == 'wait' or self.navigator.nav2_state == 'next':
                        pose = PoseStamped()
                        pose.header.frame_id = 'map'

                        goal=self.targets[self.navigator.nav_order]
                        pose.pose.position.x = goal[0]
                        pose.pose.position.y = goal[1]
                        pose.pose.orientation.w = goal[2]
                        pose.pose.orientation.z = goal[3]
                        self.navigator.start_navigage_goal(pose,goal[4])

                    if self.navigator.nav2_state == 'sent':
                        self.navigator.check_navigate_status()

                    if self.navigator.nav2_state == 'success':
                        # time.sleep(1.0)
                        ros_rgb_image, ros_depth_image = self.image_queue.get(block=True)
                        bgr_image = self.bridge.imgmsg_to_cv2(ros_rgb_image, 'bgr8')
                        depth_image = self.bridge.imgmsg_to_cv2(ros_depth_image, '16UC1')

                        if self.task_order==1:
                            self.task1_catch_garbage(bgr_image,depth_image)
                        elif self.task_order==2:
                            self.task2_put_garbage(bgr_image,depth_image)
                        elif self.task_order==3:
                            self.task3_check_fruitshop(bgr_image)
                        elif self.task_order==4:
                            self.task4_check_cat(bgr_image)
                        elif self.task_order==5:
                            self.task5_pick_delivery(bgr_image,depth_image)
                        elif self.task_order==6:
                            self.task6_put_delivery()
                        elif self.task_order==7:
                            print("全部任务完成，恭喜你！")
                        
            except Exception as e:
                self.get_logger().error(f'图像处理错误: {e}')

    def image_preprocess(self,bgr_image,depth_image):
        rh, rb = bgr_image.shape[:2]
        ih, iw = depth_image.shape[:2]
        bgr_image=bgr_image[(rh-ih)//2:rh-(rh-ih)//2,]

        # depth = np.copy(depth_image).reshape((-1, ))
        # depth[depth<=0] = 55555
        depth=depth_image

        sim_depth_image = np.clip(depth_image, 0, 2000).astype(np.float64)
        sim_depth_image = sim_depth_image / 2000.0 * 255.0
        depth_color_map = cv2.applyColorMap(sim_depth_image.astype(np.uint8), cv2.COLORMAP_JET)

        return bgr_image,depth,depth_color_map

    def task1_catch_garbage(self,bgr_image,depth_image):
        if self.task1_sent==False:
            bgr_image,depth,depth_color_map=self.image_preprocess(bgr_image,depth_image)

            vllm_result = self.parse_command("抓取前方可回收垃圾物块",bgr_image,VLLM_catch_PROMPT)
            self.get_logger().info(f"原始VLLM字符串: >>>{vllm_result}<<<")
            cleaned = re.sub(r"```json|```", "", vllm_result).strip()
            json_matches = re.findall(r"\{.*?\}", cleaned, re.DOTALL)
            if not json_matches:
                raise ValueError("未匹配到 JSON 结构")
            for jm in json_matches:
                json_data = json.loads(jm)
            data=json_data

            box = data['xyxy']
            ih, iw = bgr_image.shape[:2]
            if self.model=="qwen3-vl-plus":
                box = [int(box[0]*iw/1000), int(box[1]*ih/1000), int(box[2]*iw/1000), int(box[3]*ih/1000)]
            elif self.model=="qwen-vl-plus":
                box = [int(box[0]), int(box[1]), int(box[2]), int(box[3])]

            box_center_pixel = box_center(box)

            bgr_image=cv2.rectangle(bgr_image, (box[0],box[1]), (box[2],box[3]), [255,255,255], thickness=1, lineType=cv2.LINE_8, shift=0)
            box = [box[0], box[1], box[2] - box[0], box[3] - box[1]]
            cv2.circle(bgr_image, (int(box_center_pixel[0]),int(box_center_pixel[1])), 5, (0, 255, 0), -1)
            cv2.imshow('rect', bgr_image)

            depth_center_pixel=[0,0]
            depth_center_pixel[0] = int(((box_center_pixel[0] + 10)-(iw//2)) / 1.26 + (iw//2))
            depth_center_pixel[1] = int((box_center_pixel[1]-(ih//2)) / 1.26+(ih//2))

            self.endpoint = self.get_endpoint()

            PoseRC = self.count_position("Rect", depth_center_pixel, depth_image, self.info_msg.k, 0)

            threading.Thread(target=self.pick_garbage, args=(PoseRC,), daemon=True).start()

            self.task1_sent=True
            
    def task2_put_garbage(self,bgr_image,depth_image):
        if self.task2_start_pick==False:
            if self.need_return_origin==True:
                self.Arm_controller.move_arm([0.14,0.0,0.09],70.0,hand=-0.05,duration=500)
                self.need_return_origin=False
                return

            bgr_image,depth,depth_color_map=self.image_preprocess(bgr_image,depth_image)
            ih, iw = bgr_image.shape[:2]
            rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
            result_image = np.copy(rgb_image)
            result_image, p_y, center, r, roll=self.tracker.proc(rgb_image, result_image, [[9,142,130],[185,220,189]])

            if center is not None:
                if abs(self.last_pitch_yaw[0]-center[0]) < 60 and abs(self.last_pitch_yaw[1]-center[1]) < 60:
                    self.detect_times+=1
                    if self.detect_times > 10:
                        self.detect_times=0
                        depth_center_pixel=[0,0]
                        depth_center_pixel[0] = int(((center[0] + 10)-(iw//2)) / 1.26 + (iw//2))
                        depth_center_pixel[1] = int((center[1]-(ih//2)) / 1.26+(ih//2))
                        self.endpoint = self.get_endpoint()
                        PoseRC = self.count_position("Rect", depth_center_pixel, depth_image, self.info_msg.k, roll)

                        # 启动抓取线程
                        if PoseRC is not None:
                            threading.Thread(target=self.put_garbage, args=(PoseRC,), daemon=True).start()
                            self.task2_start_pick=True
                            self.detect_times=0

                        cv2.circle(result_image, (int(center[0]), int(center[1])), 5, (255, 255, 255), -1)
                        cv2.circle(depth_color_map, (int(depth_center_pixel[0]), int(depth_center_pixel[1])), 5, (255, 255, 255), -1)
                else:
                    if self.detect_times > 0:
                        self.detect_times-=1

                self.last_pitch_yaw = center

            cv2.imshow('rect', bgr_image)

    def task3_check_fruitshop(self,bgr_image):
        if self.task3_start_check == False:
            time.sleep(1.0)
            self.Arm_controller.set_steer([0,-0.93,2.07,0.8,0,0.8])
            time.sleep(1.0)
            self.vllm_result = self.parse_command("看看水果店里面有什么水果", bgr_image, VLLM_scene_PROMPT)
            cv2.imshow('shunkan', bgr_image)
            self.get_logger().info(f'VLLM结果: {self.vllm_result}')
            self.navigator.nav2_state='wait'
            self.tts_publish(self.vllm_result)
            time.sleep(8.0)
            self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,0.8])
            time.sleep(1.0)
            self.task_order = 4
            self.navigator.nav2_state='wait'
            self.task3_start_check=True

    def task4_check_cat(self,bgr_image):
        if self.task4_start_check == False:
            time.sleep(1.0)
            self.Arm_controller.set_steer([0,-0.93,2.07,0.8,0,0.8])
            time.sleep(1.0)
            self.vllm_result = self.parse_command("看家里的猫是否安好", bgr_image, VLLM_scene_PROMPT)
            cv2.imshow('shunkan', bgr_image)
            self.get_logger().info(f'VLLM结果: {self.vllm_result}')
            self.navigator.nav2_state='wait'
            self.tts_publish(self.vllm_result)
            time.sleep(8.0)
            self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,0.8])
            time.sleep(1.0)
            self.task_order = 5
            self.navigator.nav2_state='wait'
            self.task4_start_check=True

    def task5_pick_delivery(self,bgr_image,depth_image):
        if self.task5_start_pick==False:
            if self.need_return_origin==True:
                self.Arm_controller.move_arm([0.14,0.0,0.09],70.0,duration=500)
                self.need_return_origin=False
                return
            
            bgr_image,depth,depth_color_map=self.image_preprocess(bgr_image,depth_image)
            ih, iw = bgr_image.shape[:2]
            rgb_image = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2RGB)
            result_image = np.copy(rgb_image)
            result_image, p_y, center, r, roll=self.tracker.proc(rgb_image, result_image, [[9,142,130],[185,220,189]])
        
            if center is not None:
                
                if abs(self.last_pitch_yaw[0]-center[0]) < 60 and abs(self.last_pitch_yaw[1]-center[1]) < 60:
                    self.detect_times+=1

                    if self.detect_times > 10:
                        depth_center_pixel=[0,0]
                        depth_center_pixel[0] = int(((center[0] + 10)-(iw//2)) / 1.26 + (iw//2))
                        depth_center_pixel[1] = int((center[1]-(ih//2)) / 1.26+(ih//2))
                        self.endpoint = self.get_endpoint()
                        PoseRC = self.count_position("Rect", depth_center_pixel, depth_image, self.info_msg.k, roll)

                        # 启动抓取线程
                        if PoseRC is not None:
                            threading.Thread(target=self.pick_delivery, args=(PoseRC,), daemon=True).start()
                            self.task5_start_pick=True
                            self.detect_times=0

                        cv2.circle(result_image, (int(center[0]), int(center[1])), 5, (255, 255, 255), -1)
                        cv2.circle(depth_color_map, (int(depth_center_pixel[0]), int(depth_center_pixel[1])), 5, (255, 255, 255), -1)
                else:
                    if self.detect_times > 0:
                        self.detect_times-=1

                self.last_pitch_yaw = center

            cv2.imshow('rect', bgr_image)

    def task6_put_delivery(self):
        # 固定动作组放置
        if self.task6_start_put==False:
            time.sleep(2.0)
            threading.Thread(target=self.put_delivery, args=(), daemon=True).start()
            self.task6_start_put=True

    def pick_garbage(self, A):
        # 机械臂动作逻辑保持不变（仅替换rospy.sleep为time.sleep）
        self.moving = True

        x=A.position.x
        y=A.position.y
        z=A.position.z
        rolll=A.roll
 
        self.Arm_controller.move_arm([x,y,z-0.015],pitch=70,roll=rolll,duration=1100)
        time.sleep(0.3)
        self.Arm_controller.move_arm([x,y,z-0.015],pitch=70,roll=rolll,hand=-0.05,duration=200)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.07],pitch=70,hand=-0.05,duration=500)
        time.sleep(0.5)
        # self.Arm_controller.move_arm([0.14,0.0,0.09],pitch=70,hand=-0.05,duration=1300)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,-0.05],duration=1300) 
        time.sleep(2.0)
    
        self.moving = False
        self.task_order = 2
        self.navigator.nav2_state='wait'
        self.need_return_origin=True

    def put_garbage(self, B):
        # 机械臂动作逻辑保持不变（仅替换rospy.sleep为time.sleep）
        self.moving = True

        x=B.position.x-0.01
        y=B.position.y
        z=B.position.z
        rolll=B.roll

        self.Arm_controller.move_arm([x,y,z+0.10],pitch=80,roll=rolll,hand=-0.05,duration=1000)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.06],pitch=80,roll=rolll,hand=-0.05,duration=300)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.06],pitch=80,roll=rolll,duration=500)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.10],pitch=80,duration=600)
        time.sleep(0.5)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,-0.05],duration=1100)
        # self.Arm_controller.move_arm([0.14,0.0,0.09],pitch=70,duration=1300)
        time.sleep(2.0)

        self.moving = False
        self.task_order = 3
        self.navigator.nav2_state='wait'
        self.need_return_origin=True

    def pick_delivery(self, A):
        # 机械臂动作逻辑保持不变（仅替换rospy.sleep为time.sleep）
        self.moving = True

        x=A.position.x
        y=A.position.y
        z=A.position.z
        rolll=A.roll

        self.Arm_controller.move_arm([x,y,z],pitch=70,roll=rolll,duration=1200)
        time.sleep(0.3)
        self.Arm_controller.move_arm([x,y,z],pitch=70,roll=rolll,hand=-0.05,duration=300)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.07],pitch=70,hand=-0.05,duration=500)
        time.sleep(0.5)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,-0.05],duration=1000)
        # self.Arm_controller.move_arm([0.14,0.0,0.09],pitch=70,hand=-0.05,duration=1300)
        time.sleep(2.0)
        self.moving = False
        self.task_order = 6
        self.navigator.nav2_state='wait'

    def put_delivery(self):
        self.moving = True

        x=0.25
        y=0.0
        z=-0.04
        rolll=0.0

        self.Arm_controller.move_arm([x,y,z-0.015],pitch=70,roll=rolll,hand=-0.05,duration=1200)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z-0.015],pitch=70,roll=rolll,hand=0.80,duration=200)
        time.sleep(0.5)
        self.Arm_controller.move_arm([x,y,z+0.05],pitch=70,hand=0.80,duration=500)
        time.sleep(0.5)
        self.Arm_controller.set_steer([0,-0.93,2.07,1.55,0,0.80],duration=1000)
        # self.Arm_controller.move_arm([0.14,0.0,0.09],pitch=70,duration=1300)
        time.sleep(2.0)
        self.moving = False
        self.task_order = 7

    def count_position(self,Name,center,depth_image,K,roll):
        PWRAC=PoseWithRollAndColor()

        center_x, center_y = center

        center_x = min(639, int(center_x))
        center_y = min(479, int(center_y))

        dist = depth_image[int(center_y),int(center_x)]/1000.0

        if dist == 0:
            return None
        print("dist:",dist)
        dist += 0.015 # 物体半径补偿

        position = depth_pixel_to_camera((center_x, center_y), dist, (K[0], K[4], K[2], K[5]))

        position[0] -= 0.007  # rgb相机和深度相机tf有1cm偏移
        temp=position[0]
        position[0]=position[1]
        position[1]=-temp

        pose_end = np.matmul(matrix_hand_to_cam, xyz_euler_to_mat(position, (0, 0, 0)))  # 转换的末端相对坐标 即机械臂抓手到像素点的相对坐标
        world_pose = np.matmul(self.endpoint, pose_end)  # 转换到机械臂世界坐标
        pose_t, pose_R = mat_to_xyz_euler(world_pose)

        # if self.arm_mode=="pick":
        # pose_t[0] = (pose_t[0]-0.178) * 0.88 + 0.178
        # pose_t[0] += 0
        if self.task_order == 2:
            pose_t[0] = pose_t[0] * 0.93
        else:
            pose_t[0] = pose_t[0] * 1.02

        pose_t[1] = pose_t[1] + 0.01
        pose_t[1] = pose_t[1] * 1.08

        yaw = math.degrees(math.atan2(pose_t[1], pose_t[0]))
        if roll==90.0:
            roll=0
        if pose_t[1] <= 0:
            roll=-roll-yaw
        else:
            roll=roll+yaw
            roll=90-roll

        if roll>45.0:
            roll=roll-90.0
        elif roll<-45.0:
            roll=roll+90

        PWRAC.name = Name
        PWRAC.position.x = pose_t[0]
        PWRAC.position.y = pose_t[1]
        PWRAC.position.z = pose_t[2]
        
        if self.task_order == 5:
            PWRAC.roll = roll
        else:
            PWRAC.roll = 0 # 这里要强制平抓

        return PWRAC  # 返回位置和roll角度

class ColorFinder:
    """颜色识别类（保持原逻辑，适配ROS2图像格式）"""
    def proc(self, source_image, result_image, color_ranges):
        h, w = source_image.shape[:2]
        img = cv2.resize(source_image, (int(w/2), int(h/2)))
        img_blur = cv2.GaussianBlur(img, (3, 3), 3)
        img_lab = cv2.cvtColor(img_blur, cv2.COLOR_RGB2LAB)
        mask = cv2.inRange(img_lab, tuple(color_ranges[0]), tuple(color_ranges[1]))

        # 底部/左侧区域掩码（过滤干扰）
        mask_height = mask.shape[0]
        # crop_bottom = 30
        # mask[mask_height - crop_bottom:mask_height, :] = 0
        # mask[:, 0:30] = 0

        # 形态学滤波
        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))

        # 查找最大轮廓
        contours, _ = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        min_c = None
        max_area = 0
        for c in contours:
            area = cv2.contourArea(c)
            if area < 300:
                continue
            if area > max_area:
                max_area = area
                min_c = c

        if min_c is not None:
            rect = cv2.minAreaRect(min_c)
            center_x, center_y = rect[0]
            box = cv2.boxPoints(rect)
            box[:, 0] *= 2
            box[:, 1] *= 2
            box = np.intp(box)
            cv2.drawContours(result_image, [box], 0, (0, 0, 255), 2)

            # 绘制中心点和圆
            circle_color = (0x55, 0x55, 0x55)
            radius = cv2.minEnclosingCircle(min_c)[1]
            cv2.circle(result_image, (int(center_x*2), int(center_y*2)), int(radius*2), circle_color, 2)

            # 坐标缩放回原图尺寸
            center_x *= 2
            center_y *= 2
            return (result_image, (0, 0), (center_x, center_y), radius*2, rect[2])
        else:
            return (result_image, None, None, 0, 0)

class Nav2Goals(Node):
    def __init__(self):
        super().__init__("nav2_goals_node")  # 节点名称可自定义
        self.nav2_state = 'success'
        self.goal_state = 1
        self.navigator = BasicNavigator()
        self.beep_pub = self.create_publisher(Beep, '/beep_states', 1)
        self.next_a=False
        self.nav_order=1

    def beep_open(self):
        msg = Beep()
        msg.times = 1
        msg.on_time = 0.3
        msg.off_time = 0.1
        self.beep_pub.publish(msg)
    
    def start_navigage_goal(self, goal, next_a=False):
        if goal is not None:
            self.get_logger().info(f'发送目标: {goal.pose.position.x}, {goal.pose.position.y}')

            self.navigator.goToPose(goal)
            self.nav2_state='sent'
            self.next_a=next_a
        else:  
            self.get_logger().error('目标为空！')

    def check_navigate_status(self):
        if self.navigator.isTaskComplete():
            result = self.navigator.getResult()
            if result == TaskResult.SUCCEEDED:
                self.get_logger().info('导航成功！')
                if self.next_a==True:
                    self.nav2_state = 'next'
                else:
                    self.nav2_state = 'success'
                self.next_a=False
                self.nav_order+=1
                self.beep_open()
            else:
                self.get_logger().info('导航失败！')
                self.nav2_state = 'wait'
                self.next_a=False
        else:
            feedback = self.navigator.getFeedback()
            # self.get_logger().info(f'剩余距离: {feedback.distance_remaining:.2f} 米')

def main():
    rclpy.init()
    node = vllm_all_in_one_node('vllm_all_in_one_node')
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    node.destroy_node()

if __name__ == "__main__":
    main()
