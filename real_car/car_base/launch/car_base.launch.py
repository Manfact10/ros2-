import os
from pathlib import Path
import launch
from launch.actions import SetEnvironmentVariable
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import PushRosNamespace
import launch_ros.actions
from launch.conditions import UnlessCondition

def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('car_base')
    launch_dir = os.path.join(bringup_dir, 'launch')
    ekf_config = Path(get_package_share_directory('car_base'), 'config', 'ekf.yaml')
    imu_config = Path(get_package_share_directory('car_base'), 'config', 'imu.yaml')

    
    carto_slam = LaunchConfiguration('carto_slam', default='false')
    carto_slam_dec = DeclareLaunchArgument('carto_slam',default_value='false')
            
    car_base = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'include/base_serial.launch.py')),
    )
    
    car_cam = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'car_camera.launch.py')),
    )
    
    car_lidar = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'car_lidar.launch.py')),
    )

    choose_car = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'robot_mode_description.launch.py')),
    )

    imu_filter_node =  launch_ros.actions.Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_config]
    )
    
    robot_ekf = launch_ros.actions.Node(
            condition=UnlessCondition(carto_slam),
            package='robot_localization', 
            executable='ekf_node', 
            parameters=[ekf_config],
            remappings=[("odometry/filtered", "odom_combined")]
            )
    
    game_controller_node = launch_ros.actions.Node(
             package='joy',
             executable='joy_node',
             name='joy_node'
             )

    joy_control = launch_ros.actions.Node(
             package='car_keyboard',
             executable='joy_control',
             name='joy_control'
             )            
                              
    ld = LaunchDescription()

    ld.add_action(carto_slam_dec)
    ld.add_action(car_base)
    ld.add_action(car_cam)
    ld.add_action(car_lidar)
    ld.add_action(choose_car)
    ld.add_action(imu_filter_node)    
    ld.add_action(robot_ekf)
    ld.add_action(game_controller_node)
    ld.add_action(joy_control)

    return ld
