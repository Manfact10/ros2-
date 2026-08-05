from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource, FrontendLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # 声明一个参数，用于判断启动哪种相机 dabai、astra、aurora、ascamera、usb
    camera_type = os.environ['camera_type']
    
    
    # 获取深度相机和USB相机的launch文件路径
    dabai_launch_file = os.path.join(
        get_package_share_directory('car_base'),  
        'launch/include',
        'dabai_dcw.launch.xml'  
    )
    
    astra_launch_file = os.path.join(
        get_package_share_directory('car_base'),  
        'launch/include',
        'astra_pro.launch.xml' 
    )
    
    aurora_launch_file = os.path.join(
        get_package_share_directory('car_base'),  
        'launch/include',
        'aurora930_launch.py'   
    )
    
    ascamera_launch_file = os.path.join(
        get_package_share_directory('car_base'),  
        'launch/include',
        'ascamera.launch.py'    
    )
    
    usb_camera_launch_file = os.path.join(
        get_package_share_directory('car_base'),  
        'launch/include',
        'usb_camera.launch.py'  
    )
    
    if camera_type == 'dabai':
        camera_launch = IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(dabai_launch_file),
        )
    elif camera_type == 'astra':
        camera_launch = IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(astra_launch_file),
        )
    elif camera_type == 'aurora':
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(aurora_launch_file),
        )
    elif camera_type == 'ascamera':
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ascamera_launch_file),
        )
    else:
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(usb_camera_launch_file),
        )



    # 创建LaunchDescription并添加动作
    return LaunchDescription([
        camera_launch,
    ])
