from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 声明启动参数（可通过命令行覆盖）
    declare_image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value='/usb_cam/image_raw',
        description='ROS话题名称，用于接收输入图像'
    )

    # 声明YOLO检测节点
    yolo_node = Node(
        package='yolo11_detect',  # 包名（与节点代码所在包一致）
        executable='yolo11_detect',  # 可执行文件名（需在setup.py中配置）
        name='yolo_node',  # 节点名称
        output='screen',  # 输出到控制台
        parameters=[{
            'image_topic': LaunchConfiguration('image_topic')  # 传递图像话题参数
        }]
    )

    # 组装启动描述
    return LaunchDescription([
        declare_image_topic_arg,
        yolo_node
    ])