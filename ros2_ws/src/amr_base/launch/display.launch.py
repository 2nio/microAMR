import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('amr_base')
    urdf_file = os.path.join(pkg_path, 'urdf', 'description.urdf')
    rviz_config_path = os.path.join(pkg_path, 'rviz', 'my_robot.rviz')

    with open(urdf_file, 'r') as infp:
        robot_description = infp.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}]
        ),
        Node(
        package='joint_state_publisher',
        executable='joint_state_publisher'
        ),
        # This node opens RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_path]
        )
    ])