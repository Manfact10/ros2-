import os
from pathlib import Path
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, 
    GroupAction,
    IncludeLaunchDescription, 
    SetEnvironmentVariable,
    ExecuteProcess  # 新增：用于执行v4l2-ctl系统命令
)
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    # ========== 第一步：硬件层面设置（关闭AGC+调整亮度，优先生效） ==========
    set_cam_hw_params = ExecuteProcess(
        # 执行v4l2-ctl命令，一次性设置：关闭AGC+调低亮度+确认曝光参数
        cmd=[
            'v4l2-ctl', '-d', '/dev/video0',  # 指定摄像头设备
            '--set-ctrl=auto_exposure=1',      # 手动曝光（已确认生效）
            '--set-ctrl=exposure_time_absolute=78',  # 最低曝光
            '--set-ctrl=brightness=0',         # 亮度从50调低到0（可按需调整）
            '--set-ctrl=contrast=0'            # 可选：对比度也调低（原2→0，进一步降亮）
        ],
        output='screen',  # 输出命令执行结果，方便调试
        name='set_cam_hw_params'
    )

    # ========== 第二步：ROS2节点参数（双重保障） ==========
    cam_parameters = {
        'video_device': '/dev/video0',
        'image_width': 640,
        'image_height': 480,
        'framerate': 30.0,
        'av_device_format': 'YUV422P',
        'camera_name': 'usb_cam',
        'camera_info_url': 'package://car_base/config/usb_cam.yaml',
        # 新增：ROS2节点层面传递亮度/AGC参数（兼容部分usb_cam版本）
        'brightness': 0,          # 亮度值（0~64，越小越暗）
        'gain': 0,                # 手动增益值（0为最小值，可选）
        'contrast': 0             # 对比度（0~95，可选）
    }

    # ========== 第三步：启动usb_cam节点 ==========
    usb_cam_node = launch_ros.actions.Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        parameters=[cam_parameters],  # 传递参数
        remappings=[
            ('image_raw', '/usb_cam/image_raw'),
            ('image_raw/compressed', '/usb_cam/image_compressed'),
            ('image_raw/compressedDepth', '/usb_cam/compressedDepth'),
            ('image_raw/theora', '/usb_cam/image_raw/theora'),
            ('camera_info', '/usb_cam/camera_info'),
        ]
    )

    # ========== 组装LaunchDescription ==========
    return LaunchDescription([
        set_cam_hw_params,  # 先执行硬件参数设置（必执行）
        usb_cam_node        # 再启动摄像头节点
    ])