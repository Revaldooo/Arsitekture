"""Launch SIMULASI UTAMA: Gazebo Harmonic + arena 30x30 + vision + navigator.

Alur: gz sim (fisika + kamera) -> ros_gz_bridge (/camera/image_raw, /clock)
  -> vision_node (/gate/target) -> navigator_node (/cmd_vel)
  -> twist_stamper (TwistStamped) -> diff_drive_controller menggerakkan robot.

Robot asli (ESP32/base_node) TIDAK dipakai di simulasi — fokus sim dulu.

Contoh:
  ros2 launch robot_bringup gazebo.launch.py              # GUI + RViz (arena_30x30)
  ros2 launch robot_bringup gazebo.launch.py rviz:=false  # tanpa RViz
  ros2 launch robot_bringup gazebo.launch.py headless:=true  # server saja (SSH)
  ros2 launch robot_bringup gazebo.launch.py world:=/path/ke/custom.sdf  # world lain
"""
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.substitutions import (Command, LaunchConfiguration, PathJoinSubstitution)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def _default_world():
    # map utama: src/diffbot_description/urdf/arena_30x30.sdf
    return os.path.join(get_package_share_directory('diffbot_description'),
                        'urdf', 'arena_30x30.sdf')


def _gz_args(context):
    world = context.launch_configurations.get('world', '')
    if not world:
        world = _default_world()
    headless = context.launch_configurations.get('headless', 'false') == 'true'
    flag = ' -s' if headless else ''
    return [f'{world} -r{flag} --render-engine ogre2']


def _gz_sim(context):
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                         'gz_sim.launch.py')),
        launch_arguments={'gz_args': _gz_args(context),
                          'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    bringup = FindPackageShare('robot_bringup')
    desc = FindPackageShare('diffbot_description')

    robot_desc = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([desc, 'urdf', 'diffbot.urdf.xacro'])]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='tampilkan RViz'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='gz sim tanpa GUI (untuk SSH/headless)'),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution(
                [desc, 'urdf', 'arena_30x30.sdf']),
            description='full path world SDF (default: arena_30x30.sdf)'),
        DeclareLaunchArgument('x', default_value='1.0528',
                              description='posisi spawn X (start_box arena 3x3)'),
        DeclareLaunchArgument('y', default_value='-1.2805',
                              description='posisi spawn Y (start_box arena 3x3)'),
        DeclareLaunchArgument('yaw', default_value='1.5708',
                              description='yaw spawn (1.57 = menghadap +Y ke arrow_start)'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
             output='screen'),

        OpaqueFunction(function=_gz_sim),

        # spawn robot di start_box arena (1.0528, -1.2805),
        # menghadap +Y (ke arrow_start). Override: x:=.. y:=.. yaw:=..
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-topic', 'robot_description', '-name', 'diffbot',
                        '-x', LaunchConfiguration('x'),
                        '-y', LaunchConfiguration('y'),
                        '-z', '0.05',
                        '-Y', LaunchConfiguration('yaw')]),

        # NOTE: JANGAN hapus spawner — controller_manager TIDAK auto-load kontroler
        # dari <parameters> plugin gz_ros2_control. Spawner harus menunggu robot +
        # plugin gz_ros2_control siap; jika dimulai terlalu cepat, controller manager
        # akan timeout dan gagal mengaktifkan joint_state_broadcaster.
        TimerAction(
            period=5.0,
            actions=[Node(package='controller_manager', executable='spawner', output='screen',
                         arguments=['--controller-manager', '/controller_manager',
                                   '--controller-manager-timeout', '60',
                                   '--param-file',
                                   PathJoinSubstitution([bringup, 'config', 'controllers.yaml']),
                                   'joint_state_broadcaster', 'diff_drive_controller'])],
        ),

        # bridge kamera + clock Gazebo -> ROS
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': PathJoinSubstitution([bringup, 'config', 'gz_bridge.yaml']),
                          'use_sim_time': True}]),

        # vision + navigasi (pakai sim time)
        Node(package='vision_detector', executable='vision_node', output='screen',
             parameters=[PathJoinSubstitution([bringup, 'config', 'vision_params.yaml']),
                         {'use_sim_time': True}]),
        Node(package='gate_navigator', executable='navigator_node', output='screen',
             parameters=[PathJoinSubstitution([bringup, 'config', 'nav_params.yaml']),
                         {'use_sim_time': True}]),
        # Twist -> TwistStamped (kontroler versi ini hanya dengar stamped)
        Node(package='gate_navigator', executable='twist_stamper', output='screen',
             parameters=[{'use_sim_time': True,
                          'in_topic': '/cmd_vel',
                          'out_topic': '/diff_drive_controller/cmd_vel',
                          'frame_id': 'base_footprint'}]),
        # /diff_drive_controller/odom -> /odom (konvensi ROS)
        Node(package='gate_navigator', executable='odom_relay', output='screen',
             parameters=[{'use_sim_time': True}]),

        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             parameters=[{'use_sim_time': True}],
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'view.rviz'])]),
    ])
