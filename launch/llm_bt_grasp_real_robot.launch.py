#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    """Generate launch description for LLM BT Grasp with real robot and RealSense camera"""
    
    # Declare launch arguments
    robot_model_arg = DeclareLaunchArgument(
        'robot_model',
        default_value='m1013',
        description='Doosan robot model (m1013, a0509, etc.)'
    )
    
    host_arg = DeclareLaunchArgument(
        'host',
        default_value='127.0.0.1',  # Default to localhost - must be set via config or argument
        description='Robot controller IP address (set via config file or launch argument)'
    )
    
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='12345',
        description='Robot controller port'
    )
    
    use_realsense_arg = DeclareLaunchArgument(
        'use_realsense',
        default_value='true',
        description='Use RealSense camera (true/false)'
    )
    
    # Include Doosan robot launch for real robot
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('dsr_bringup2'),
                'launch',
                'dsr_bringup2_rviz.launch.py'
            ])
        ]),
        launch_arguments={
            'mode': 'real',
            'host': LaunchConfiguration('host'),
            'port': LaunchConfiguration('port'),
            'model': LaunchConfiguration('robot_model')
        }.items()
    )
    
    # RealSense camera launch
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'),
                'launch',
                'rs_launch.py'
            ])
        ]),
        condition=IfCondition(LaunchConfiguration('use_realsense')),
        launch_arguments={
            'enable_color': 'true',
            'enable_depth': 'true',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'color_width': '640',
            'color_height': '480',
            'depth_width': '640',
            'depth_height': '480',
            'fps': '30'
        }.items()
    )
    
    # Configuration file path
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('llm_bt_grasp'),
            'config',
            'llm_bt_grasp_real_robot.yaml'
        ]),
        description='Path to configuration file'
    )
    
    # Default config file path (for nodes that need it)
    default_config_file = PathJoinSubstitution([
        FindPackageShare('llm_bt_grasp'),
        'config',
        'llm_bt_grasp_real_robot.yaml'
    ])
    
    # LLM BT Grasp nodes
    generate_bt_server = Node(
        package='llm_bt_grasp',
        executable='generate_bt_server.py',
        name='generate_bt_server',
        output='screen',
        parameters=[LaunchConfiguration('config_file'), {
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
        host_arg,
        port_arg,
        use_realsense_arg,
        config_file_arg,
        robot_launch,
        realsense_launch,
        generate_bt_server,
        detect_objects_server,
        bt_executor,
        status_query_server,
        speech_node
    ])
