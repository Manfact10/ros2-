# ROS2 小车代码库

ROS2 小车项目源码，包含 **Gazebo 仿真** 与 **实车** 两套工作区。

## 目录结构

```
├── interfaces_configs/   # 接口 + 配置归档（消息定义、nav2 配置、URDF，只读速查）
├── cpp_code/             # cpp 功能代码归档（gazebo/ 与 real/ 分开，只读速查）
├── gazebo_sim/   # Gazebo 仿真包
│   ├── bme_gazebo_basics            # 小车 URDF 模型 + 差速/麦克纳姆轮运动示例
│   ├── bme_gazebo_perception        # 感知示例（颜色追踪等）
│   ├── bme_ros2_navigation          # 导航：slam_toolbox 建图、amcl 定位、nav2 参数
│   ├── bme_ros2_navigation_py       # 导航 Python 脚本（航点、初始位姿、加载地图）
│   ├── bme_ros2_simple_arm          # 机械臂 URDF 模型
│   ├── bme_ros2_simple_arm_moveit_config  # MoveIt2 配置
│   └── bme_ros2_simple_arm_py       # 机械臂 Python（逆运动学、关节角度）
│
└── real_car/     # 实车（树莓派）包
    ├── car_base       # 底盘驱动（/cmd_vel → /odom 接口）
    ├── car_msg        # 自定义消息定义
    ├── car_urdf       # 实车 URDF / mesh
    ├── car_slam       # 建图（slam_toolbox）
    ├── car_nav2       # nav2 导航配置与 launch
    ├── car_vision     # 视觉：YOLO、mediapipe、颜色识别
    ├── car_yolo       # YOLO 检测
    ├── car_llm        # 大模型语音交互（ASR → LLM → TTS → ROS 控制）
    ├── car_llm_examples  # LLM 场景示例（抓取、导航、识别）
    ├── car_app        # 应用层（手势、颜色追踪、雷达控制等）
    ├── car_keyboard   # 键盘控制
    ├── car_rviz2      # rviz 配置
    ├── xf_mic_asr_offline  # 讯飞离线语音识别
    └── yeahbot_tools  # 工具库
```

## 环境变量

LLM 相关代码统一通过环境变量读取 API Key（**不硬编码密钥**）：

```bash
export DASHSCOPE_API_KEY=your_key_here
```

## 模型权重

模型权重与媒体缓存（`.pt` / `.task` / `.tflite` / `.onnx` / `.pcm`）不随仓库分发，按需自行下载或通过 LFS / 网盘管理。
