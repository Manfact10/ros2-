import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_bme_gazebo_basics = get_package_share_directory('bme_gazebo_basics')

    # Safe Gazebo model path
    gazebo_models_path = os.path.dirname(pkg_bme_gazebo_basics)
    if 'GZ_SIM_RESOURCE_PATH' in os.environ:
        os.environ['GZ_SIM_RESOURCE_PATH'] += os.pathsep + gazebo_models_path
    else:
        os.environ['GZ_SIM_RESOURCE_PATH'] = gazebo_models_path

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Open RViz.'
    )

    teleop_launch_arg = DeclareLaunchArgument(
        'teleop', default_value='false',
        description='Open keyboard teleop in a new terminal window (requires xterm).'
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='world.sdf',
        description='Name of the Gazebo world file to load'
    )

    model_arg = DeclareLaunchArgument(
        'model', default_value='mogi_bot_mecanum.urdf',
        description='Name of the URDF description to load'
    )

    urdf_file_path = PathJoinSubstitution([
        pkg_bme_gazebo_basics,
        'urdf',
        LaunchConfiguration('model')
    ])

    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bme_gazebo_basics, 'launch', 'world.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(pkg_bme_gazebo_basics, 'rviz', 'rviz.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': True}]
    )

    spawn_urdf_node = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'mogi_bot',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '0.2', '-Y', '0.0'
        ],
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command(['xacro ', urdf_file_path]),
            'use_sim_time': True
        }],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static')
        ]
    )

    bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'use_sim_time': True}],
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry@gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState@gz.msgs.Model',
            '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
        ]
    )

    # Keyboard teleop node. Publishes Twist messages to /cmd_vel which the
    # ros_gz_bridge forwards to Gazebo where the MecanumDrive plugin drives
    # the wheels. Enabled only when teleop:=true (requires xterm).
    # For a more reliable setup, start teleop manually in a separate terminal:
    #   ros2 run teleop_twist_keyboard teleop_twist_keyboard
    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        output='screen',
        prefix='xterm -e',
        parameters=[{'use_sim_time': True}],
        remappings=[('/cmd_vel', '/cmd_vel')],
        condition=IfCondition(LaunchConfiguration('teleop')),
    )

    ld = LaunchDescription()
    ld.add_action(rviz_launch_arg)
    ld.add_action(teleop_launch_arg)
    ld.add_action(world_arg)
    ld.add_action(model_arg)
    ld.add_action(world_launch)
    ld.add_action(rviz_node)
    ld.add_action(spawn_urdf_node)
    ld.add_action(robot_state_publisher_node)
    ld.add_action(bridge_node)
    ld.add_action(teleop_node)

    return ld
