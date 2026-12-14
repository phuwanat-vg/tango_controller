import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    config_path = LaunchConfiguration('config').perform(context)
    with open(config_path) as f:
        cfg = yaml.safe_load(f)

    sys_cfg = cfg['bringup']
    lidar_cfg = sys_cfg['lidar']
    tf_cfg = sys_cfg['laser_tf']
    base_params = dict(cfg['tangobase'])

    use_ekf_arg = LaunchConfiguration('use_ekf').perform(context).strip().lower()
    use_ekf = sys_cfg['use_ekf'] if use_ekf_arg == '' else use_ekf_arg == 'true'

    lidar_port = LaunchConfiguration('lidar_port').perform(context).strip() or lidar_cfg['port']

    base_params['publish_tf'] = not use_ekf
    base_remaps = [('/cmd_vel', '/cmd_vel')]
    if not use_ekf:
        base_remaps.append(('/odom/raw', '/odom'))

    nodes = [
        Node(
            package='tango_controller',
            executable='tangobase_interface',
            name='tangobase_interface',
            output='screen',
            parameters=[base_params],
            remappings=base_remaps,
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_laser',
            arguments=[
                str(tf_cfg['x']), str(tf_cfg['y']), str(tf_cfg['z']),
                str(tf_cfg['yaw']), str(tf_cfg['pitch']), str(tf_cfg['roll']),
                'base_link', lidar_cfg['frame_id'],
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('sllidar_ros2'), 'launch',
                f"sllidar_{lidar_cfg['model']}_launch.py")),
            launch_arguments={
                'serial_port': lidar_port,
                'frame_id': lidar_cfg['frame_id'],
            }.items(),
        ),
    ]

    if use_ekf:
        nodes.append(Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(os.path.dirname(config_path), 'ekf.yaml')],
            remappings=[('/odometry/filtered', '/odom')],
        ))

    return nodes


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('tango_controller'), 'config', 'bringup.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('use_ekf', default_value=''),
        DeclareLaunchArgument('lidar_port', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
