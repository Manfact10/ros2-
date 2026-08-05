#!/usr/bin/env python3
# coding=utf8

from multiprocessing import Process, Queue
import cv2,rclpy,time,threading,queue,base64,message_filters,re,json,math,os
import numpy as np

from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from message_filters import ApproximateTimeSynchronizer
from sensor_msgs.msg import Image as RosImage
from geometry_msgs.msg import Pose
import car_vision.Kinematics as Kinematics
from car_vision.arm_ik_sdk import matrix_hand_to_cam
from car_vision.transform import xyz_quat_to_mat, xyz_euler_to_mat, mat_to_xyz_euler, depth_pixel_to_camera, box_center, distance, pixels_to_world

import car_vision.arm_ik_sdk as arm_ik_sdk
from car_msg.msg import PoseWithRollAndColor,PoseWithRollAndColorArray

from openai import OpenAI
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo

VLLM_PROMPT = '''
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

api_key = os.environ.get("DASHSCOPE_API_KEY", "")
base_url = "https://dashscope.aliyuncs.com/compatible-mode/v1"

close_cv_then_pub=False

class vllm_shape_pick_node(Node):
    def __init__(self,name):
        # ROS2节点初始化（继承Node类）
        super().__init__(name)
        self.last_shape = "none"
        self.moving = False
        self.count = 0
        self.running = True
        self.bridge = CvBridge()
        self.user_command_queue=Queue()
        self.Kinematics = Kinematics.DoF5_ARM_Kinematics()
        self.joints = [0.0, 0.0, 0.0, 0.0, 0.0]
        self.pose = Pose()
        self.info_msg=None
        self.endpoint=None
        self.arm_mode="pick"
        self.vllm_result_queue=Queue()
        self.model="qwen3-vl-plus"

        self.Arm_controller = arm_ik_sdk.ArmControl(self)
        time.sleep(2.0)
        self.Arm_controller.move_arm([0.14,0.0,0.09],70.0)
        time.sleep(2.0)

        if self.endpoint is None:
            self.endpoint = self.get_endpoint()

        self.client= OpenAI(api_key=api_key, base_url=base_url)

        # ROS2消息同步订阅（适配message_filters）
        cb_group = ReentrantCallbackGroup()
        self.rgb_sub = message_filters.Subscriber(self, RosImage, '/camera/color/image_raw', callback_group=cb_group)
        self.depth_sub = message_filters.Subscriber(self, RosImage, '/camera/depth/image_raw', callback_group=cb_group)
        self.info_sub = self.create_subscription(CameraInfo, '/camera/depth/camera_info', self.caminfo_callback, qos_profile_sensor_data)

        # 时间同步（参数与ROS1一致：队列大小2，时间误差0.03s）
        self.sync = ApproximateTimeSynchronizer([self.rgb_sub, self.depth_sub], 2, 0.03)
        self.sync.registerCallback(self.multi_callback)  # ROS2用小写register_callback

        self.image_queue = queue.Queue(maxsize=1)
        self.result_img_pub = self.create_publisher(RosImage, '/vision/result', 1)
        self.tts_text_pub = self.create_publisher(String, '/tts_node/tts_text', 1)
        self.pick_sub = self.create_subscription(String, '/chat_model/whichone', self.stringinfo_callback, qos_profile_sensor_data)

        threading.Thread(target=self.image_proc, daemon=True).start()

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

    def pick_A(self, A):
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
        self.Arm_controller.move_arm([0.0,-0.14,0.08],pitch=70,hand=-0.05,duration=1200)
        time.sleep(2.0)
        self.moving = False

    def put_B(self, B):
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
        self.Arm_controller.move_arm([0.14,0.0,0.09],pitch=70,duration=1300)
        time.sleep(2.0)

        self.moving = False

    def image_proc(self):
        time_now=time.time()
        while self.running:
            if time.time() - time_now > 0.1:
                time_now=time.time()

                ros_rgb_image, ros_depth_image = self.image_queue.get(block=True)
                try:
                    bgr_image = self.bridge.imgmsg_to_cv2(ros_rgb_image, 'bgr8')
                    depth_image = self.bridge.imgmsg_to_cv2(ros_depth_image, '16UC1')

                    rh, rb = bgr_image.shape[:2]
                    ih, iw = depth_image.shape[:2]
                    bgr_image=bgr_image[(rh-ih)//2:rh-(rh-ih)//2,]

                    depth = np.copy(depth_image).reshape((-1, ))
                    depth[depth<=0] = 55555

                    sim_depth_image = np.clip(depth_image, 0, 2000).astype(np.float64)
                    sim_depth_image = sim_depth_image / 2000.0 * 255.0
                    depth_color_map = cv2.applyColorMap(sim_depth_image.astype(np.uint8), cv2.COLORMAP_JET)

                    if not self.user_command_queue.empty() and self.moving == False:
                        user_command = self.user_command_queue.get()
                        self.get_logger().info(f'收到用户指令: {user_command}')
                        try:
                            vllm_result = self.parse_command(user_command,bgr_image)
                            self.get_logger().info(f"原始VLLM字符串: >>>{vllm_result}<<<")
                            cleaned = re.sub(r"```json|```", "", vllm_result).strip()
                            json_matches = re.findall(r"\{.*?\}", cleaned, re.DOTALL)
                            if not json_matches:
                                raise ValueError("未匹配到 JSON 结构")
                            for jm in json_matches:
                                json_data = json.loads(jm)
                                self.vllm_result_queue.put(json_data)
                                print("data",json_data)
                        except Exception as e:
                            self.get_logger().error(f'VLLM识别出错: {e}')
         

                    if self.vllm_result_queue.qsize() > 0 and self.moving == False:
                        try:
                            data=self.vllm_result_queue.get()
                            self.arm_mode=data['mode']
                            box = data['xyxy']
                            img_h, img_w = bgr_image.shape[:2]

                            if self.model=="qwen3-vl-plus":
                                box = [int(box[0]*img_w/1000), int(box[1]*img_h/1000), int(box[2]*img_w/1000), int(box[3]*img_h/1000)]
                            elif self.model=="qwen-vl-plus":
                                box = [int(box[0]), int(box[1]), int(box[2]), int(box[3])]

                            box_center_pixel = box_center(box)

                            bgr_image=cv2.rectangle(bgr_image, (box[0],box[1]), (box[2],box[3]), [255,255,255], thickness=1, lineType=cv2.LINE_8, shift=0)
                            box = [box[0], box[1], box[2] - box[0], box[3] - box[1]]

                            cv2.circle(bgr_image, (int(box_center_pixel[0]),int(box_center_pixel[1])), 5, (0, 255, 0), -1)
                            if not close_cv_then_pub:
                                cv2.imshow('rect', bgr_image)

                            depth_center_pixel=[0,0]
                            depth_center_pixel[0] = int(((box_center_pixel[0] + 10)-(iw//2)) / 1.26 + (iw//2))
                            depth_center_pixel[1] = int((box_center_pixel[1]-(ih//2)) / 1.26+(ih//2))

                            self.endpoint = self.get_endpoint()

                            PoseRC = self.count_position("Rect", depth_center_pixel, depth_image, self.info_msg.k, 0)
                            
                            if self.arm_mode=="pick":
                                threading.Thread(target=self.pick_A, args=(PoseRC,)).start()
                            elif self.arm_mode=="put":
                                threading.Thread(target=self.put_B, args=(PoseRC,)).start()

                        except Exception as e:
                            self.get_logger().error(f'解析VLLM结果错误: {e}')

                    result_image = np.concatenate([bgr_image, depth_color_map, ], axis=1)
                    if not close_cv_then_pub:
                        cv2.imshow('image', result_image)
                    else:
                        self.result_img_pub.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))

                    # 退出逻辑（ROS2适配）
                    if cv2.waitKey(1) & 0XFF == 27:
                        self.get_logger().info("用户按下ESC，退出节点")
                        rclpy.shutdown()
                        cv2.destroyAllWindows()

                except Exception as e:
                    self.get_logger().error(f"图像处理回调错误: {str(e)}")

    def count_position(self,Name,center,depth_image,K,roll):
        PWRAC=PoseWithRollAndColor()

        center_x, center_y = center

        center_x = min(639, int(center_x))
        center_y = min(479, int(center_y))

        dist = depth_image[int(center_y),int(center_x)]/1000.0
        if dist == 0:
            if self.arm_mode=="pick":
                dist=0.263 # 经典值
            elif self.arm_mode=="put":
                dist=0.234 # 经典值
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

        if self.arm_mode=="pick":
            # x轴系数主要跟机械臂前后倾倒角度有关
            pose_t[0] = pose_t[0] * 1.02 # 0.93
            # y轴系数主要与机械臂左右夹取位置有关
            pose_t[1] = pose_t[1] + 0.01
            pose_t[1] = pose_t[1] * 1.08
            # z轴系数主要与夹取物体高度有关
            pose_t[2] = pose_t[2] + 0.0
        elif self.arm_mode=="put":
            pose_t[0] = pose_t[0]+0.035
            pose_t[0] = pose_t[0]*0.85

            pose_t[1] = pose_t[1]*0.85
            pose_t[1] = pose_t[1]-0.04

        yaw = math.degrees(math.atan2(pose_t[1], pose_t[0]))
        if roll==90.0:
            roll=0
        if pose_t[1] <= 0:
            roll=-roll-yaw
        else:
            roll=roll+yaw
            roll=90-roll

        PWRAC.name = Name
        PWRAC.position.x = pose_t[0]
        PWRAC.position.y = pose_t[1]
        PWRAC.position.z = pose_t[2]
        PWRAC.roll = 0 # 这里要强制平抓
        return PWRAC  # 返回位置和roll角度

def main():
    # ROS2初始化
    rclpy.init()
    node = vllm_shape_pick_node('vllm_shape_pick_node')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()