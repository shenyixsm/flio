import os.path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node


def next_map_file_path():
    """Return a new PCD path without replacing an existing map."""
    base_path = '/nav/maps/mid360_map.pcd'
    if not os.path.lexists(base_path):
        return base_path

    index = 1
    while True:
        candidate = f'/nav/maps/mid360_map_{index}.pcd'
        if not os.path.lexists(candidate):
            return candidate
        index += 1


def generate_launch_description():
    package_path = get_package_share_directory('fast_lio_map')
    default_config_path = os.path.join(package_path, 'config')
    default_rviz_config_path = os.path.join(
        package_path, 'rviz', 'fastlio.rviz')
    default_map_file_path = next_map_file_path()

    use_sim_time = LaunchConfiguration('use_sim_time')
    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')
    map_file_path = LaunchConfiguration('map_file_path')
    rviz_use = LaunchConfiguration('rviz')
    rviz_cfg = LaunchConfiguration('rviz_cfg')
    avoid_cpu_cores = LaunchConfiguration('avoid_cpu_cores')

    cpu_affinity_wrapper = os.path.join(
        get_package_prefix('fast_lio_map'),
        'lib',
        'fast_lio_map',
        'cpu_affinity_wrapper.py',
    )
    cpu_affinity_environment = {
        'CPU_AFFINITY_AVOID_CORES': avoid_cpu_cores,
    }

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    declare_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )
    declare_map_file_path_cmd = DeclareLaunchArgument(
        'map_file_path', default_value=default_map_file_path,
        description='PCD path used by the /map_save service'
    )
    declare_rviz_cmd = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Use RViz to monitor results'
    )
    declare_rviz_config_path_cmd = DeclareLaunchArgument(
        'rviz_cfg', default_value=default_rviz_config_path,
        description='RViz config file path'
    )
    declare_avoid_cpu_cores_cmd = DeclareLaunchArgument(
        'avoid_cpu_cores', default_value='2,3',
        description=(
            'Comma-separated logical CPU IDs to exclude from FAST-LIO and RViz '
            '(for example 2,3 or 2-3). Use an empty value to disable.'
        )
    )

    fast_lio_node = Node(
        package='fast_lio_map',
        executable='fastlio_mapping',
        parameters=[PathJoinSubstitution([config_path, config_file]),
                    {'use_sim_time': use_sim_time,
                     'map_file_path': map_file_path}],
        output='screen',
        prefix=cpu_affinity_wrapper,
        additional_env=cpu_affinity_environment,
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        prefix=cpu_affinity_wrapper,
        additional_env=cpu_affinity_environment,
        condition=IfCondition(rviz_use)
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_path_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(declare_map_file_path_cmd)
    ld.add_action(declare_rviz_cmd)
    ld.add_action(declare_rviz_config_path_cmd)
    ld.add_action(declare_avoid_cpu_cores_cmd)

    ld.add_action(fast_lio_node)
    ld.add_action(rviz_node)

    return ld
