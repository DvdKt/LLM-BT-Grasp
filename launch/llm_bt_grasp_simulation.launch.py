#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    """Generate launch description for LLM BT Grasp with Gazebo simulation"""
    
    # Declare launch arguments
    robot_model_arg = DeclareLaunchArgument(
        'robot_model',
        default_value='m1013',
        description='Doosan robot model (m1013, a0509, etc.)'
    )
    
    # Configuration file path
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('llm_bt_grasp'),
            'config',
            'llm_bt_grasp.yaml'
        ]),
        description='Path to configuration file'
    )
    
    # Include Gazebo simulation launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('dsr_bringup2'),
                'launch',
                'dsr_bringup2_gazebo.launch.py'
            ])
        ]),
        launch_arguments={
            'mode': 'virtual',
            'host': '127.0.0.1',
            'port': '12346',
            'model': LaunchConfiguration('robot_model'),
            'name': 'dsr01',
            'x': '0',
            'y': '0',
            'gz': 'true'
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
        output='screen',
        parameters=[LaunchConfiguration('config_file')]
    )
    
    bt_executor = Node(
        package='llm_bt_grasp',
        executable='bt_executor_node.py',
        name='bt_executor',
        output='screen',
        parameters=[LaunchConfiguration('config_file')]
    )
    
    status_query_server = Node(
        package='llm_bt_grasp',
        executable='status_query_server.py',
        name='status_query_server',
        output='screen',
        parameters=[LaunchConfiguration('config_file')]
    )
    
    speech_node = Node(
        package='llm_bt_grasp',
        executable='speech_text_speech_node.py',
        name='speech_text_speech',
        output='screen',
        parameters=[LaunchConfiguration('config_file')]
    )
    
    return LaunchDescription([
        robot_model_arg,
        config_file_arg,
        gazebo_launch,
        generate_bt_server,
        detect_objects_server,
        bt_executor,
        status_query_server,
        speech_node
    ])
