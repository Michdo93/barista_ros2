import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    turtlebot_5_config = os.path.join(get_package_share_directory('localization_server'), 'config', 'turtlebot_5_amcl_config.yaml')

    # map_file = os.path.join(get_package_share_directory('localization_server'), 'config', 'starbots_new_edited.yaml')

    return LaunchDescription([
            
        Node(
            namespace='turtlebot_5',
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[turtlebot_5_config]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{'use_sim_time': False},
                        {'autostart': True},
                        {'bond_timeout':0.0},
                        {'node_names': ['turtlebot_5/amcl']}]
        )
    ])