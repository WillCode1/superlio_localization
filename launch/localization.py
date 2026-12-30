"""Launch the standalone Super-LIO localization node, optionally with RViz."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE = 'superlio_localization'


def start_localization(context, share):
    config = share / 'config' / LaunchConfiguration('config').perform(context)
    if not config.is_file():
        raise FileNotFoundError(f'Robot configuration not found: {config}')
    parameters = [str(config), str(share / 'config' / 'localization.yaml')]
    overrides = {}
    for arg, key in [('map_path', 'official.map_path'),
                     ('algorithm', 'relocalization.algorithm_type'),
                     ('log_dir', 'lio.localization.log_dir')]:
        value = LaunchConfiguration(arg).perform(context)
        if value:
            overrides[key] = ParameterValue(value, value_type=str)
    imu_odom = LaunchConfiguration('imu_odom').perform(context)
    if imu_odom:
        overrides['publish.imu_odom'] = imu_odom == 'true'
    if overrides:
        parameters.append(overrides)
    return [Node(package=PACKAGE, executable='relocation_node', name='relocation_node',
                 parameters=parameters, output='screen')]


def generate_launch_description():
    share = Path(get_package_share_directory(PACKAGE))
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='mid360s.yaml',
                              description='Robot YAML file name or absolute path'),
        DeclareLaunchArgument('map_path', default_value='',
                              description='Override the directory containing globalmap.pcd'),
        DeclareLaunchArgument('algorithm', default_value='',
                              choices=['', 'bbs3d', 'scan_context', 'manually_set']),
        DeclareLaunchArgument('log_dir', default_value='', description='Override health log directory'),
        DeclareLaunchArgument('imu_odom', default_value='', choices=['', 'true', 'false'],
                              description='Override IMU-rate odometry for both IMU and robot frames'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=start_localization, args=[share]),
        Node(package='rviz2', executable='rviz2', name='localization_rviz',
             arguments=['-d', str(share / 'rviz' / 'localization.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
