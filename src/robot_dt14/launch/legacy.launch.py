import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():

    pkg_name = 'robot_dt14'
    pkg_share = get_package_share_directory(pkg_name)
    pkg_parent = os.path.dirname(pkg_share)
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[pkg_parent]
    )

    camera_file = os.path.join(
        pkg_share,
        'camera',
        'camera.sdf'
    )

    # 1. GAZIBO SIM
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': f'-r {camera_file}'
        }.items(),
    )

    # 2. DESKRIPSI ROBOT
    robot_urdf = os.path.join(
        pkg_share,
        'urdf',
        'robot_ros.urdf'
    )

    with open(robot_urdf, 'r') as f:
        robot_desc = f.read()

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True
        }]
    )
    # Menyambungkan joint sasis dengan joint roda dinamis
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robot',
            '-string', robot_desc,
            '-x', '0.34',
            '-y', '0.4',
            '-z', '0.065'
        ],
        output='screen'
    )

    # 3. DESKRIPSI LAPANGAN (FIELD)
    field_urdf_path = os.path.join(
        pkg_share,
        'field',
        'urdf',
        'field.urdf'      
    )

    with open(field_urdf_path, 'r') as f:
        field_desc = f.read()

    field_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='field_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': field_desc,
            'use_sim_time': True
        }],
        remappings=[
            ('/robot_description', '/field_description') # Diubah agar tidak bentrok dengan robot
        ]
    )

    spawn_field = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', field_urdf_path,
            '-name', 'field',
            '-z', '0.01'
        ],
        output='screen'
    )

    # 4. NODE TF STATIC (Penyambung Koordinat Dunia ke Lapangan & Robot)
    # Menghubungkan titik 0 odom ke link lapangan ('field')
    static_tf_odom_to_field = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'field'],
        output='screen'
    )

    # Menyediakan link jika base_link / base belum terhubung sempurna ke odom saat awal spawn
    static_tf_odom_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0.2', '0.4', '0.0', '0', '0', '0', 'odom', 'base'],
        output='screen'
    )

    # 5. TARGET
    spawn_target = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', os.path.join(pkg_share, 'target', 'target.sdf'),
            '-name', 'target',
            '-x', '-0.5',
            '-y', '-0.5',
            '-z', '0.075'
        ],
        output='screen'
    )

    # 6. BRIDGE & LAINNYA
    bridge_config_path = os.path.join(pkg_share, 'config', 'bridge.yaml')
    yaml_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config_path
        }],
        output='screen'
    )

    camera_gui = Node(
        package='robot_dt14',
        executable='camera_legacy.py',
        output='screen'
    )

    strategy_node = Node(
        package='robot_dt14',
        executable='strat_legacy.py',
        output='screen'
    )

    # # 7. RVIZ2
    # rviz_node = Node(
    #     package='rviz2',
    #     executable='rviz2',
    #     name='rviz2',
    #     parameters=[{'use_sim_time': True}],
    #     output='screen'
    # )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        robot_state_publisher,
        field_state_publisher, # Ditambahkan
        spawn_field,
        static_tf_odom_to_field, # Ditambahkan
        static_tf_odom_to_base, # Ditambahkan
        spawn_robot,
        yaml_bridge,
        camera_gui,
        strategy_node,
        spawn_target,
        # rviz_node,
        joint_state_publisher
    ])