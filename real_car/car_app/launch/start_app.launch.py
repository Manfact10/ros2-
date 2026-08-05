from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
import os  # 必须保留：读取系统环境变量

def generate_launch_description():
    # 读取/etc/environment中的camera_type（转小写），默认值usb
    camera_type_env = os.environ.get('camera_type', 'usb').lower()  # 转小写确保判断统一

    # ========== 1. 固定启动的节点/Launch文件（不受摄像头类型影响） ==========
    base_serial_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('car_base'),
            'launch/car_base.launch.py'
        ])
    )

    rosbridge_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('rosbridge_server'),
            'launch/rosbridge_websocket_launch.xml'
        ])
    )

    web_video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
        output='screen'
    )

    app_color_tracking = Node(
        package='car_app',
        executable='app_color_tracking',
        name='app_color_tracking',
        output='screen'
    )

    app_lidar_controller = Node(
        package='car_app',
        executable='app_lidar_controller',
        name='app_lidar_controller',
        output='screen'
    )

    app_line_following = Node(
        package='car_app',
        executable='app_line_following',
        name='app_line_following',
        output='screen'
    )

    app_hand_gesture_arm = Node(
        package='car_app',
        executable='app_hand_gesture_arm',
        name='app_hand_gesture_arm',
        output='screen'
    )

    app_color_threshold = Node(
        package='car_app',
        executable='app_color_threshold',
        name='app_color_threshold',
        output='screen'
    )

    # ========== 2. 根据环境变量camera_type判断启动的节点 ==========
    # 初始化节点/动作列表（先添加固定部分）
    launch_entities = [
        base_serial_launch,
        rosbridge_launch,
        web_video_server_node,
        app_color_tracking,
        app_lidar_controller,
        app_line_following,
        app_hand_gesture_arm,
        app_color_threshold
    ]
    

    # ========== 3. 返回最终的Launch描述 ==========
    return LaunchDescription(launch_entities)