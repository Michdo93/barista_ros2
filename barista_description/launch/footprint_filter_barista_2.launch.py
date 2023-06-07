from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="laser_filters",
            executable="scan_to_scan_filter_chain",
            parameters=[
                PathJoinSubstitution([
                    get_package_share_directory("barista_description"),
                    "config", "footprint_filter_barista_2.yaml",
                ])],
            remappings=[('/scan','/barista_2/scan_unfiltered'),
                        ('/scan_filtered', '/barista_2/scan'),]
        )
    ])
