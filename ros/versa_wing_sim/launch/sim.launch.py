import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    path = os.path.join(get_package_share_directory('versa_wing_sim'),
                         'config', 'bridge.yaml')
    drone_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': path}],
        output='screen',
    )
    return LaunchDescription([drone_bridge])
