import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    controller_yaml_turtlebot_5 = os.path.join(get_package_share_directory('path_planner_server'), 'config', 'controller_turtlebot_5.yaml')
    bt_navigator_yaml_turtlebot_5 = os.path.join(get_package_share_directory('path_planner_server'), 'config', 'bt_navigator_turtlebot_5.yaml')
    planner_yaml_turtlebot_5 = os.path.join(get_package_share_directory('path_planner_server'), 'config', 'planner_server_turtlebot_5.yaml')
    recovery_yaml_turtlebot_5 = os.path.join(get_package_share_directory('path_planner_server'), 'config', 'recovery_turtlebot_5.yaml')
    
    return LaunchDescription([     
        
        # Nodes for turtlebot_5

        Node(
            namespace='turtlebot_5',
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[controller_yaml_turtlebot_5]),

        Node(
            namespace='turtlebot_5',
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[planner_yaml_turtlebot_5]),
            
        Node(
            namespace='turtlebot_5',
            package='nav2_recoveries',
            executable='recoveries_server',
            name='recoveries_server',
            parameters=[recovery_yaml_turtlebot_5],
            output='screen'),

        Node(
            namespace='turtlebot_5',
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[bt_navigator_yaml_turtlebot_5]),
        
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='turtlebot_5_lifecycle_manager_pathplanner',
            output='screen',
            parameters=[{'autostart': True},
                        {'bond_timeout':0.0},
                        {'node_names': [
                                        'turtlebot_5/planner_server',
                                        'turtlebot_5/controller_server',
                                        'turtlebot_5/recoveries_server',
                                        'turtlebot_5/bt_navigator'
                                        ]}])
       
    ])
