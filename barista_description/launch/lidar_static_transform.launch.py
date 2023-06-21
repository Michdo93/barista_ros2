from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            output="screen" ,
            arguments=["0.103", "0", "0.232", "0", "0", "0", "barista_1/base_link", "barista_1/laser_sensor_link"]
        )
    ])
