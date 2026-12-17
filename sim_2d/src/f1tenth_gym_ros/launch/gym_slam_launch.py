import os
import yaml
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    ld = LaunchDescription()
    pkg_share = get_package_share_directory('f1tenth_gym_ros')
    config = os.path.join(pkg_share, 'config', 'sim.yaml')
    config_dict = yaml.safe_load(open(config, 'r'))
    has_opp = config_dict['bridge']['ros__parameters']['num_agent'] > 1

    slam_params_file = os.path.expanduser('~/F1-10/configs/slam_2d_params.yaml')
    if not os.path.exists(slam_params_file):
        slam_params_file = '/home/amir/F1-10/configs/slam_2d_params.yaml'

    bridge_node = Node(
        package='f1tenth_gym_ros',
        executable='gym_bridge',
        name='bridge',
        parameters=[config, {'slam_mode': True}]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz',
        arguments=['-d', os.path.join(pkg_share, 'launch', 'gym_bridge.rviz')]
    )

    ego_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='ego_robot_state_publisher',
        parameters=[{
            'robot_description': Command([
                'xacro ', os.path.join(pkg_share, 'launch', 'ego_racecar.xacro')
            ])
        }],
        remappings=[('/robot_description', 'ego_robot_description')]
    )

    opp_robot_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='opp_robot_state_publisher',
        parameters=[{
            'robot_description': Command([
                'xacro ', os.path.join(pkg_share, 'launch', 'opp_racecar.xacro')
            ])
        }],
        remappings=[('/robot_description', 'opp_robot_description')]
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox'),
                'launch',
                'online_async_launch.py'
            )
        ),
        launch_arguments={
            'slam_params_file': slam_params_file,
            'use_sim_time': 'false',
        }.items()
    )

    ld.add_action(rviz_node)
    ld.add_action(bridge_node)
    ld.add_action(ego_robot_publisher)
    if has_opp:
        ld.add_action(opp_robot_publisher)
    ld.add_action(slam_launch)

    return ld
