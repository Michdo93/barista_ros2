#!/usr/bin/python3
# -*- coding: utf-8 -*-
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_prefix


def generate_launch_description():

    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    pkg_box_bot_gazebo = get_package_share_directory('box_bot_gazebo')

    # Where the dummy barsita description models of the robots are
    barista_description_package_name = "barista_description"
    barista_install_dir = get_package_prefix(barista_description_package_name)

    gazebo_models_path = os.path.join(pkg_box_bot_gazebo, 'models')

    # Plugins
    gazebo_plugins_name = "gazebo_plugins"
    gazebo_plugins_name_path_install_dir = get_package_prefix(
        gazebo_plugins_name)


    # The slot car plugin is inside here
    plugin_pkg = "rmf_robot_sim_gz_classic_plugins"
    try:
        plugin_dir = get_package_prefix(plugin_pkg)
    except:
        plugin_dir = ""
        print("No package found="+str(plugin_pkg))

    plugin_building_pkg = "rmf_building_sim_gz_classic_plugins"
    try:
        plugin_building_dir = get_package_prefix(plugin_building_pkg)
    except:
        plugin_building_dir = ""
        print("No package found="+str(plugin_building_dir))


    pkg_theconstruct_rmf_demos = get_package_share_directory(
        'theconstruct_rmf_demos')
    gazebo_models_path = os.path.join(pkg_theconstruct_rmf_demos, 'models')

    #############################################
    # Panda Plugins and Models
    panda_description_package_name = "panda_robot_bringup"
    panda_install_dir = get_package_prefix(
        panda_description_package_name)

    # Plugins
    gazebo_ros2_control_name = "gazebo_ros2_control"
    gazebo_ros2_control_path_install_dir = get_package_prefix(
        gazebo_ros2_control_name)


    if 'GAZEBO_MODEL_PATH' in os.environ:
        os.environ['GAZEBO_MODEL_PATH'] = os.environ['GAZEBO_MODEL_PATH'] + gazebo_models_path + ':' + barista_install_dir + '/share' + ':' + gazebo_models_path + ':' + panda_install_dir + "/share"
    else:
        os.environ['GAZEBO_MODEL_PATH'] = gazebo_models_path + ':' + barista_install_dir + '/share' + ':' + gazebo_models_path+ ':' + panda_install_dir + "/share"

    if 'GAZEBO_PLUGIN_PATH' in os.environ:
        os.environ['GAZEBO_PLUGIN_PATH'] = os.environ['GAZEBO_PLUGIN_PATH'] + ':' + \
            gazebo_plugins_name_path_install_dir + '/lib' + ':' + \
            plugin_dir + '/lib' + '/rmf_robot_sim_gz_classic_plugins' + ':' + \
            plugin_building_dir + '/lib' + '/rmf_building_sim_gz_classic_plugins' ':' + \
            gazebo_ros2_control_path_install_dir + '/lib'
    else:
        os.environ['GAZEBO_PLUGIN_PATH'] = gazebo_plugins_name_path_install_dir + \
            '/lib' + ':' + plugin_dir + '/lib' + '/rmf_robot_sim_gz_classic_plugins' + \
            ':' + plugin_building_dir + '/lib' + '/rmf_building_sim_gz_classic_plugins' ':' + \
            gazebo_ros2_control_path_install_dir + '/lib'

    print("GAZEBO MODELS PATH=="+str(os.environ["GAZEBO_MODEL_PATH"]))
    print("GAZEBO PLUGINS PATH=="+str(os.environ["GAZEBO_PLUGIN_PATH"]))

    # Gazebo launch
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py'),
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=[os.path.join(
                pkg_box_bot_gazebo, 'worlds', 'pantry_robotarm_gzweb.world'), ''],
            description='SDF world file'),
        DeclareLaunchArgument(
            'verbose', default_value='true',
            description='Set "true" to increase messages written to the terminal.'
        ),
        gzserver
    ])
