#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    """Generate launch description for the complete LLM BT Grasp system"""
    
    # Declare launch arguments
    robot_model_arg = DeclareLaunchArgument(
        'robot_model',
        default_value='m1013',
        description='Doosan robot model (m1013, a0509, etc.)'
    )
    
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='virtual',
        description='Robot mode: real or virtual'
    )
    
    host_arg = DeclareLaunchArgument(
        'host',
        default_value='127.0.0.1',
        description='Robot controller IP address'
    )
    
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='12345',
        description='Robot controller port'
    )
    
    # Include Doosan robot launch
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('dsr_bringup2'),
                'launch',
                'dsr_bringup2_rviz.launch.py'
            ])
        ]),
        launch_arguments={
            'mode': LaunchConfiguration('mode'),
            'host': LaunchConfiguration('host'),
            'port': LaunchConfiguration('port'),
            'model': LaunchConfiguration('robot_model')
        }.items()
    )
    
    # LLM BT Grasp nodes
    generate_bt_server = Node(
        package='llm_bt_grasp',
        executable='generate_bt_server.py',
        name='generate_bt_server',
        output='screen',
        parameters=[{
            'hf_token': os.getenv('HF_TOKEN', '')
        }]
    )
    
    detect_objects_server = Node(
        package='llm_bt_grasp',
        executable='detect_objects_server.py',
        name='detect_objects_server',
        output='screen'
    )
    
    bt_executor = Node(
        package='llm_bt_grasp',
        executable='bt_executor_node.py',
        name='bt_executor',
        output='screen'
    )
    
    status_query_server = Node(
        package='llm_bt_grasp',
        executable='status_query_server.py',
        name='status_query_server',
        output='screen'
    )
    
    speech_node = Node(
        package='llm_bt_grasp',
        executable='speech_text_speech_node.py',
        name='speech_text_speech',
        output='screen'
    )
    
    return LaunchDescription([
        robot_model_arg,
        mode_arg,
        host_arg,
        port_arg,
        robot_launch,
        generate_bt_server,
        detect_objects_server,
        bt_executor,
        status_query_server,
        speech_node
    ])
