"""Launch simulasi: RViz + fake camera test + vision + navigator (tanpa Gazebo)."""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_desc = ParameterValue(
        Command(['xacro ',
                 PathJoinSubstitution([FindPackageShare('diffbot_description'),
                                       'urdf', 'diffbot.urdf.xacro'])]),
        value_type=str)
    return LaunchDescription([
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen'),
        Node(package='robot_base', executable='base_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'base_params.yaml'])]),
        Node(package='vision_detector', executable='vision_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'vision_params.yaml'])]),
        Node(package='gate_navigator', executable='navigator_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'nav_params.yaml'])]),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('diffbot_description'), 'rviz', 'view.rviz'])]),
    ])
