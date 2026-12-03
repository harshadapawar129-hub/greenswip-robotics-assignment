import os
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(os.path.expanduser('~/greenswip_assignment'), 'ekf_fixed.yaml')

    return LaunchDescription([
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_tf',
            arguments=['--x', '0', '--y', '0', '--z', '0.1',
                       '--frame-id', 'base_link',
                       '--child-frame-id', 'imu_link'],
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[cfg],
        ),
    ])
