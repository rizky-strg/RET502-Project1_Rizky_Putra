import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, SetEnvironmentVariable, TimerAction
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
    launch_rviz = LaunchConfiguration('launch_rviz')
    display_debug = LaunchConfiguration('display_debug_window')
    sync_robot_initial = LaunchConfiguration('sync_robot_initial_pose')
    continuous_robot_sync = LaunchConfiguration('continuous_robot_sync')

    declarations = [
        DeclareLaunchArgument(
            'camera_topic',
            default_value='/overhead_camera/image_raw',
            description='Gazebo camera for simulation-only tests, or the real USB camera topic.',
        ),
        DeclareLaunchArgument('use_esp32', default_value='false'),
        DeclareLaunchArgument('esp32_ip', default_value='192.168.0.50'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('display_debug_window', default_value='false'),
        DeclareLaunchArgument('sync_robot_initial_pose', default_value='true'),
        DeclareLaunchArgument('continuous_robot_sync', default_value='false'),
    ]

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[pkg_parent, ':', EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')],
    )

    world_file = os.path.join(pkg_share, 'camera', 'camera.sdf')
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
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

    # Field frame is at the arena centre; map starts at the physical bottom-left.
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
    # map start (0.18,0.18) -> Gazebo (-0.72,-0.47)
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robot', '-string', robot_description,
            '-x', '-0.72', '-y', '-0.47', '-z', '0.065',
        ],
        output='screen',
    )
    # White target. Vision continuously moves it to the physical target location.
    spawn_target = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', os.path.join(pkg_share, 'target', 'target.sdf'),
            '-name', 'target', '-x', '0.0', '-y', '0.0', '-z', '0.045',
        ],
        output='screen',
    )

    # A reusable pool avoids expensive create/delete calls on every camera frame.
    # The first four positions make simulation-only testing immediately visible;
    # real-camera detections overwrite them and unused models are parked outside.
    demo_positions = [
        (-0.55, -0.30),
        (-0.30, 0.28),
        (0.05, 0.05),
        (0.38, -0.25),
        (0.58, 0.30),
    ]
    obstacle_spawns = []
    for index in range(5):
        if index < len(demo_positions):
            x, y = demo_positions[index]
            z = 0.055
        else:
            x, y, z = 3.0 + 0.15 * index, 3.0, -0.50
        create_obstacle = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-file', os.path.join(pkg_share, 'obstacle', 'obstacle.sdf'),
                '-name', f'dynamic_obstacle_{index}',
                '-x', str(x), '-y', str(y), '-z', str(z),
            ],
            output='screen',
        )
        obstacle_spawns.append(
            TimerAction(period=2.6 + 0.12 * index, actions=[create_obstacle])
        )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': os.path.join(pkg_share, 'config', 'bridge.yaml')}],
    )

    config_file = os.path.join(pkg_share, 'config', 'digital_twin.yaml')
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
                'display_debug_window': ParameterValue(display_debug, value_type=bool),
                'publish_robot_tf': False,
                'publish_robot_marker': False,
                'require_robot_for_status': False,
            },
        ],
    )
    planner = Node(
        package='robot_dt14',
        executable='astar_planner.py',
        name='astar_planner',
        output='screen',
        parameters=[config_file, {'use_sim_time': True}],
        remappings=[('/vision/robot_pose', '/sim/robot_pose')],
    )
    controller = Node(
        package='robot_dt14',
        executable='path_controller.py',
        name='path_controller',
        output='screen',
        parameters=[config_file, {'use_sim_time': True, 'enabled_on_start': True}],
        remappings=[('/vision/robot_pose', '/sim/robot_pose')],
    )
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
            },
        ],
    )
    gazebo_sync = Node(
        package='robot_dt14',
        executable='gazebo_pose_sync.py',
        name='gazebo_pose_sync',
        output='screen',
        parameters=[
            config_file,
            {
                'use_sim_time': True,
                'sync_robot_initial_pose': ParameterValue(sync_robot_initial, value_type=bool),
                'continuous_robot_sync': ParameterValue(continuous_robot_sync, value_type=bool),
            },
        ],
    )
    esp32_bridge = Node(
        package='robot_dt14',
        executable='esp32_udp_bridge.py',
        name='esp32_udp_bridge',
        output='screen',
        condition=IfCondition(use_esp32),
        parameters=[config_file, {'esp32_ip': ParameterValue(esp32_ip, value_type=str)}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(launch_rviz),
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'digital_twin_ground_truth.rviz')],
        parameters=[{'use_sim_time': True}],
    )

    delayed_spawns = TimerAction(period=2.0, actions=[spawn_field, spawn_robot, spawn_target])
    delayed_gazebo_sync = TimerAction(period=4.5, actions=[gazebo_sync])

    version_banner = LogInfo(
        msg=(
            f'[DT14_GROUND_TRUTH_FIXED_V1] package={pkg_share} | field=1.8x1.3 m (tag-centre) | '
            'target=WHITE | obstacles=RED | robot_feedback=GAZEBO_GROUND_TRUTH | tags=[1,2,3] | strict_roi=ON | robot_red_mask=0.04m'
        )
    )

    return LaunchDescription(
        declarations
        + [
            version_banner,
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
            delayed_gazebo_sync,
            esp32_bridge,
            rviz,
            *obstacle_spawns,
        ]
    )
