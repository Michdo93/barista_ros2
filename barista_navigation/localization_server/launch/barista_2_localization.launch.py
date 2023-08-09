import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    
    barista_2_config = os.path.join(get_package_share_directory('localization_server'), 'config', 'barista_2_amcl_config.yaml')

    return LaunchDescription([

         
        Node(
            namespace='barista_2',
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[barista_2_config],
            #remappings=[('/tf','/barista_2/tf'), ('/tf_static','/barista_2/tf_static')]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='barista_2_lifecycle_manager_localization',
            output='screen',
            parameters=[{'use_sim_time': False},
                        {'autostart': True},
                        {'bond_timeout':0.0},
                        #{'node_names': ['barista_2/amcl']}]
                        {'node_names': ['barista_2/amcl']}]
        )
    ])
