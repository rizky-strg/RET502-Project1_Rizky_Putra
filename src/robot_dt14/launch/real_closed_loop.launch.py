#!/usr/bin/env python3
"""Real closed-loop navigation with AprilTag feedback and smooth Gazebo following."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_dt14')
    pkg_parent = os.path.dirname(pkg_share)

    camera_topic = LaunchConfiguration('camera_topic')
    use_esp32 = LaunchConfiguration('use_esp32')
    esp32_ip = LaunchConfiguration('esp32_ip')
    esp32_port = LaunchConfiguration('esp32_port')
    launch_rviz = LaunchConfiguration('launch_rviz')
    display_debug = LaunchConfiguration('display_debug_window')
    real_max_linear = LaunchConfiguration('real_max_linear_mps')
    real_max_angular = LaunchConfiguration('real_max_angular_rps')
    gazebo_max_linear = LaunchConfiguration('gazebo_max_linear_mps')
    gazebo_max_angular = LaunchConfiguration('gazebo_max_angular_rps')

    declarations = [
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/real_camera/image_raw',
            description='Real overhead USB-camera image topic.',
        ),
        DeclareLaunchArgument('use_esp32', default_value='true'),
        DeclareLaunchArgument('esp32_ip', default_value='192.168.0.50'),
        DeclareLaunchArgument('esp32_port', default_value='8888'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('display_debug_window', default_value='false'),
        DeclareLaunchArgument('real_max_linear_mps', default_value='0.025'),
        DeclareLaunchArgument('real_max_angular_rps', default_value='0.18'),
        DeclareLaunchArgument('gazebo_max_linear_mps', default_value='0.35'),
        DeclareLaunchArgument('gazebo_max_angular_rps', default_value='2.20'),
    ]

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            pkg_parent,
            ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ],
    )

    world_file = os.path.join(pkg_share, 'camera', 'camera.sdf')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            )
        ),
        launch_arguments={'gz_args': f'-r {world_file}'}.items(),
    )

    robot_urdf = os.path.join(pkg_share, 'urdf', 'robot_ros.urdf')
    with open(robot_urdf, 'r', encoding='utf-8') as stream:
        robot_description = stream.read()

    field_urdf = os.path.join(pkg_share, 'field', 'urdf', 'field.urdf')
    with open(field_urdf, 'r', encoding='utf-8') as stream:
        field_description = stream.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    field_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='field_state_publisher',
        output='screen',
        parameters=[{'robot_description': field_description, 'use_sim_time': True}],
        remappings=[('/robot_description', '/field_description')],
    )

    map_to_field = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_field',
        arguments=['0.90', '0.65', '0', '0', '0', '0', 'map', 'field'],
        output='screen',
    )

    spawn_field = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', field_urdf, '-name', 'field', '-z', '0.01'],
        output='screen',
    )

    # Gazebo starts at map (0.18, 0.18), which is (-0.72, -0.47) from field centre.
    # The model is never pose-teleported after spawn; gazebo_real_follower drives it.
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robot',
            '-string', robot_description,
            '-x', '-0.72',
            '-y', '-0.47',
            '-z', '0.065',
        ],
        output='screen',
    )

    spawn_target = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', os.path.join(pkg_share, 'target', 'target.sdf'),
            '-name', 'target',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.035',
        ],
        output='screen',
    )

    obstacle_spawns = []
    for index in range(5):
        create_obstacle = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', os.path.join(pkg_share, 'obstacle', 'obstacle.sdf'),
                '-name', f'dynamic_obstacle_{index}',
                '-x', str(3.0 + 0.15 * index),
                '-y', '3.0',
                '-z', '-0.50',
            ],
            output='screen',
        )
        obstacle_spawns.append(
            TimerAction(period=2.6 + 0.12 * index, actions=[create_obstacle])
        )

    # The bridge configuration names the ROS command /cmd_vel. Remap that one
    # endpoint to /cmd_vel_gz so only the smooth Gazebo follower drives Gazebo.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge_real_closed_loop',
        output='screen',
        parameters=[
            {'config_file': os.path.join(pkg_share, 'config', 'bridge_real_closed_loop.yaml')}
        ],
    )

    config_file = os.path.join(pkg_share, 'config', 'digital_twin.yaml')

    # Real AprilTag pose owns map->base in this mode. This makes the RViz
    # RobotModel represent the real robot, with no competing Gazebo TF.
    overhead_tracker = Node(
        package='robot_dt14',
        executable='overhead_tracker.py',
        name='overhead_tracker',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': True,
                'image_topic': camera_topic,
                'display_debug_window': ParameterValue(
                    display_debug,
                    value_type=bool,
                ),
                'actual_base_frame': 'base',
                'publish_robot_tf': True,
                'publish_robot_marker': False,
                'require_robot_for_status': True,
            },
        ],
    )

    # No pose remap: A* starts from /vision/robot_pose (real AprilTag).
    planner = Node(
        package='robot_dt14',
        executable='astar_planner.py',
        name='astar_planner',
        output='screen',
        parameters=[config_file, {'use_sim_time': True}],
    )

    # No pose remap: controller closes the loop on the real AprilTag pose.
    # Only the real robot receives this command.
    controller = Node(
        package='robot_dt14',
        executable='path_controller.py',
        name='path_controller_real',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': True,
                'enabled_on_start': False,
                'max_linear_mps': ParameterValue(real_max_linear, value_type=float),
                'max_angular_rps': ParameterValue(real_max_angular, value_type=float),
                'pose_timeout_s': 0.70,
                'path_timeout_s': 1.50,
            },
        ],
        remappings=[('/cmd_vel', '/cmd_vel_real')],
    )

    # This node still publishes /sim/robot_pose for feedback to the follower,
    # but TF is disabled to avoid fighting the real AprilTag map->base TF.
    ground_truth_pose = Node(
        package='robot_dt14',
        executable='gazebo_ground_truth_pose.py',
        name='gazebo_ground_truth_pose',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': True,
                'robot_entity': 'robot',
                'map_frame': 'map',
                'base_frame': 'base',
                'gazebo_origin_x': -0.90,
                'gazebo_origin_y': -0.65,
                'pose_z': 0.0,
                'publish_tf': False,
            },
        ],
    )

    gazebo_follower = Node(
        package='robot_dt14',
        executable='gazebo_real_follower.py',
        name='gazebo_real_follower',
        output='screen',
        parameters=[
            os.path.join(pkg_share, 'config', 'real_closed_loop.yaml'),
            {
                'use_sim_time': True,
                'max_linear_mps': ParameterValue(
                    gazebo_max_linear,
                    value_type=float,
                ),
                'max_angular_rps': ParameterValue(
                    gazebo_max_angular,
                    value_type=float,
                ),
            },
        ],
    )

    # Target and obstacle models continue following the real camera. Robot pose
    # synchronization is completely disabled here, so no repeated teleporting.
    gazebo_sync = Node(
        package='robot_dt14',
        executable='gazebo_pose_sync.py',
        name='gazebo_pose_sync_objects_only',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': True,
                'sync_robot_initial_pose': True,
                'continuous_robot_sync': False,
            },
        ],
    )

    esp32_bridge = Node(
        package='robot_dt14',
        executable='esp32_udp_bridge.py',
        name='esp32_udp_bridge',
        output='screen',
        condition=IfCondition(use_esp32),
        parameters=[
            config_file,
            {
                'esp32_ip': ParameterValue(esp32_ip, value_type=str),
                'esp32_port': ParameterValue(esp32_port, value_type=int),
            },
        ],
        remappings=[('/cmd_vel', '/cmd_vel_real')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(launch_rviz),
        arguments=[
            '-d',
            os.path.join(pkg_share, 'rviz', 'digital_twin_ground_truth.rviz'),
        ],
        parameters=[{'use_sim_time': True}],
    )

    delayed_spawns = TimerAction(
        period=2.0,
        actions=[spawn_field, spawn_robot, spawn_target],
    )
    delayed_object_sync = TimerAction(period=4.5, actions=[gazebo_sync])
    delayed_follower = TimerAction(period=4.8, actions=[gazebo_follower])

    banner = LogInfo(
        msg=(
            '[DT14_REAL_CLOSED_LOOP] A*=REAL_APRILTAG | '
            'controller=/cmd_vel_real | Gazebo=smooth breadcrumb follower | '
            'robot teleport=OFF | navigation starts DISABLED'
        )
    )

    return LaunchDescription(
        declarations
        + [
            banner,
            set_gz_resource_path,
            gz_sim,
            robot_state_publisher,
            field_state_publisher,
            map_to_field,
            bridge,
            delayed_spawns,
            overhead_tracker,
            planner,
            controller,
            ground_truth_pose,
            delayed_object_sync,
            delayed_follower,
            esp32_bridge,
            rviz,
            *obstacle_spawns,
        ]
    )
