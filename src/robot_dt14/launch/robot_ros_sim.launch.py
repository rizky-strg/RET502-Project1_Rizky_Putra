import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('robot_dt14')
    pkg_parent = os.path.dirname(pkg_share)
    launch_rviz = LaunchConfiguration('launch_rviz')

    world_file = os.path.join(pkg_share, 'camera', 'camera.sdf')
    robot_urdf = os.path.join(pkg_share, 'urdf', 'robot_ros.urdf')
    field_urdf = os.path.join(pkg_share, 'field', 'urdf', 'field.urdf')

    with open(robot_urdf, 'r', encoding='utf-8') as stream:
        robot_description = stream.read()
    with open(field_urdf, 'r', encoding='utf-8') as stream:
        field_description = stream.read()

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

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    field_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='field_state_publisher',
        parameters=[{'robot_description': field_description, 'use_sim_time': True}],
        remappings=[('/robot_description', '/field_description')],
        output='screen',
    )

    spawn_field = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-file', field_urdf, '-name', 'field', '-z', '0.01'],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robot',
            '-string', robot_description,
            '-x', '-0.72', '-y', '-0.47', '-z', '0.065',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': os.path.join(pkg_share, 'config', 'bridge.yaml')}],
        output='screen',
    )

    # For this isolated test, map and odom share the same origin.
    map_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_manual_test',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        output='screen',
    )

    odom_tf = Node(
        package='robot_dt14',
        executable='simple_sim_odom_tf.py',
        name='simple_sim_odom_tf',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(launch_rviz),
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'robot_ros_sim.rviz')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=[pkg_parent, ':', EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')],
        ),
        gz_sim,
        robot_state_publisher,
        field_state_publisher,
        bridge,
        map_to_odom,
        odom_tf,
        rviz,
        TimerAction(period=2.0, actions=[spawn_field, spawn_robot]),
    ])
