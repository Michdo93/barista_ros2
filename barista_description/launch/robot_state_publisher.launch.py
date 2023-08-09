#!/usr/bin/env python3

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.actions import OpaqueFunction
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch.actions import TimerAction

def launch_setup(context, *args, **kwargs):
    entity_name = LaunchConfiguration('entity_name').perform(context)
    # ROBOT STATE PUBLISHER
    xacro_file = 'mule_barista.xacro'
    package_description = "barista_description"
    robot_desc_path = os.path.join(get_package_share_directory(package_description), "robot", xacro_file)

    robot_state_publisher_node = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            namespace=entity_name,
        parameters=[{'frame_prefix': entity_name+'/', 'use_sim_time': True, 'robot_description': Command(['xacro ', robot_desc_path, ' robot_name:=', entity_name])}],
        output="screen"
    )
    
    joint_state_publisher_node = Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            namespace=entity_name,
        parameters=[{'frame_prefix': entity_name+'/', 'use_sim_time': True, 'robot_description': Command(['xacro ', robot_desc_path, ' robot_name:=', entity_name])}],
        output="screen"
    )

    # Spawn ROBOT Set Gazebo
    return [robot_state_publisher_node, joint_state_publisher_node]


def generate_launch_description(): 

    entity_name_arg = DeclareLaunchArgument('entity_name', default_value='barista_1')   

    return LaunchDescription([
        entity_name_arg,
        OpaqueFunction(function = launch_setup)
        ])

