from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Use the flattened URDF (already generated from xacro)
    pkg_share = get_package_share_directory('ur20_display')
    urdf_file = os.path.join(pkg_share, 'urdf', 'ur20_with_gripper.urdf')

    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # Standard robot_state_publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}],
    )

    # Joint configuration parameter for the UR20 (in radians)
    joint_positions = [0.0, -1.57, 1.57, 0.0, 0.0, 0.0]

    ur20_state_publisher_node = Node(
        package='ur20_display',
        executable='ur20_state_publisher',
        name='ur20_state_publisher',
        output='screen',
        parameters=[{'joint_positions': joint_positions}],
    )

    # Optional RViz config
    rviz_config = os.path.join(pkg_share, 'rviz', 'ur20_display.rviz')
    rviz_args = ['-d', rviz_config] if os.path.exists(rviz_config) else []

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=rviz_args,
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher_node,
        ur20_state_publisher_node,
        rviz_node,
    ])