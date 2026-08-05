import os
from pathlib import Path
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    lidar_dir = get_package_share_directory('car_base')
    lidar_launch_dir = os.path.join(lidar_dir, 'launch/include')

    a1 = IncludeLaunchDescription(
           PythonLaunchDescriptionSource(os.path.join(lidar_launch_dir, 'rplidar_a1_launch.py')),)
    c1 = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(lidar_launch_dir, 'rplidar_c1_launch.py')),)            
    

    ld = LaunchDescription()
    '''
    Please select your lidar here, options include:
    a1,c1

    '''
    ld.add_action(c1)

    return ld
