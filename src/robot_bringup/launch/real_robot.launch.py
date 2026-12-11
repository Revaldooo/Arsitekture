"""Launch utama robot asli: description + ESP32 bridge + vision + navigator + webcam."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim = LaunchConfiguration('use_sim', default='false')
    robot_desc = ParameterValue(
        Command(['xacro ',
                 PathJoinSubstitution([FindPackageShare('diffbot_description'),
                                       'urdf', 'diffbot.urdf.xacro'])]),
        value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim', default_value='false'),

        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'use_sim_time': use_sim,
                         'robot_description': robot_desc}],
            output='screen'),

        Node(package='robot_base', executable='base_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'base_params.yaml'])]),

        # webcam USB (ganti ke camera driver lain bila perlu)
        Node(package='usb_cam', executable='usb_cam_node_exe', output='screen',
             parameters=[{'video_device': '/dev/video0', 'image_width': 640,
                          'image_height': 480, 'framerate': 30.0}],
             remappings=[('image_raw', '/camera/image_raw')]),

        Node(package='vision_detector', executable='vision_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'vision_params.yaml'])]),

        Node(package='gate_navigator', executable='navigator_node', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('robot_bringup'),
                                               'config', 'nav_params.yaml'])]),
    ])
