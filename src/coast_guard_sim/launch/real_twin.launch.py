"""Launch Robot Fisik DT-14 Coast Guard + Kamera Overhead Nyata + Digital Twin Gazebo Harmonic.

Mode penggunaan:
  1) Robot Fisik + Kamera Nyata + Gazebo Digital Twin (default):
       ros2 launch coast_guard_sim real_twin.launch.py esp32_ip:=192.168.0.50
  2) Robot Fisik + Kamera Nyata TANPA Gazebo (lebih ringan):
       ros2 launch coast_guard_sim real_twin.launch.py twin:=false esp32_ip:=192.168.0.50
  3) Mode Manual / Teleop (menguji kamera, ArUco, Digital Twin tanpa jalan otomatis):
       ros2 launch coast_guard_sim real_twin.launch.py mode:=manual

Argumen penting:
  twin:=true|false           jalankan Gazebo Harmonic Digital Twin (default true)
  use_camera:=true|false     jalankan v4l2_camera USB (default true)
  video_device:=/dev/video2  device webcam overhead USB
  use_esp32:=true|false      kirim cmd_vel & LED ke ESP32 via UDP (default true)
  esp32_ip:=192.168.0.50     IP ESP32 (atau 'auto' untuk auto-discovery UDP)
  mode:=auto|manual          auto = navigator otonom; manual = teleop
  auto_start:=true|false     false = tunggu tekan [ENTER] atau ./start_robot.sh
  use_imu_fusion:=true|false fusi yaw GY-25 dari ESP32 dengan ArUco (default true)
"""

import os
import re
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('coast_guard_sim')
    pkg_parent = os.path.dirname(pkg)
    robot_pkg = get_package_share_directory('robot_dt14')

    sys.path.insert(0, os.path.join(pkg, 'scripts'))
    sys.path.insert(0, os.path.join(pkg, 'tools'))
    from course_lib import Course
    from generate_world import generate

    default_course = os.path.join(pkg, 'config', 'course_real.yaml')
    real_cfg = os.path.join(pkg, 'config', 'real_hardware.yaml')
    course = Course(default_course)
    world_file = generate(default_course, '/tmp/coast_guard_sim/coast_guard_twin.sdf', pkg)

    with open(os.path.join(robot_pkg, 'urdf', 'robot_ros.urdf'), 'r', encoding='utf-8') as f:
        robot_description = f.read()
    robot_description, _ = re.subn(
        r'<mesh filename="package://robot_dt14/meshes/markers/apriltag_3\.dae"\s+scale="[^"]*"\s*/>',
        '<mesh filename="package://coast_guard_sim/meshes/markers/aruco_robot.dae" '
        f'scale="{course.robot_marker_size} {course.robot_marker_size} {course.robot_marker_size}"/>',
        robot_description)

    args = [
        DeclareLaunchArgument('twin', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('direct_camera', default_value='true'),
        DeclareLaunchArgument('video_device', default_value='/dev/video2'),
        DeclareLaunchArgument('pixel_format', default_value='MJPG'),
        DeclareLaunchArgument('camera_width', default_value='1920'),
        DeclareLaunchArgument('camera_height', default_value='1080'),
        DeclareLaunchArgument('camera_fps', default_value='60'),
        DeclareLaunchArgument('use_esp32', default_value='true'),
        DeclareLaunchArgument('esp32_ip', default_value='192.168.0.50'),
        DeclareLaunchArgument('esp32_port', default_value='8888'),
        DeclareLaunchArgument('mode', default_value='auto'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('use_imu_fusion', default_value='false'),
        DeclareLaunchArgument('use_calibration', default_value='false'),
        DeclareLaunchArgument('disable_autofocus', default_value='false'),
        DeclareLaunchArgument('manual_focus', default_value='-1',
                              description='-1=biarkan fokus/autofocus tajam; >=0=isi focus_absolute (mis. 15)'),
        DeclareLaunchArgument('manual_exposure', default_value='0',
                              description='0=auto brightness; >0 (mis. 120)=shutter cepat manual anti-blur'),
        DeclareLaunchArgument('calib_file', default_value='~/.config/coast_guard_sim/camera_calib.yaml'),
        DeclareLaunchArgument('course_file', default_value=default_course),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('webcam_window', default_value='true'),
        DeclareLaunchArgument('capture_dir', default_value='~/coast_guard_captures'),
    ]

    use_twin = LaunchConfiguration('twin')
    use_camera = LaunchConfiguration('use_camera')
    direct_camera = LaunchConfiguration('direct_camera')
    use_esp32 = LaunchConfiguration('use_esp32')
    course_file = LaunchConfiguration('course_file')
    wall_time = {'use_sim_time': False}
    common = {'course_file': course_file}

    gz_flags = PythonExpression(["'-r ' + ('' if '", LaunchConfiguration('gui'), "' == 'true' else '-s ')"])
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                   'launch', 'gz_sim.launch.py')),
        condition=IfCondition(use_twin),
        launch_arguments={'gz_args': [gz_flags, world_file]}.items())

    wx, wy = course.map_to_world(course.start_pose[0], course.start_pose[1])
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        condition=IfCondition(use_twin),
        arguments=['-name', 'robot', '-string', robot_description,
                   '-x', f'{wx:.4f}', '-y', f'{wy:.4f}', '-z', '0.045',
                   '-Y', f'{course.start_pose[2]:.5f}'])

    twin_nodes = [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge_twin',
             output='screen', condition=IfCondition(use_twin),
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge_twin.yaml')}]),
        Node(package='coast_guard_sim', executable='gt_pose.py', output='screen',
             condition=IfCondition(use_twin),
             parameters=[common, wall_time, {'publish_tf': False}]),
        Node(package='coast_guard_sim', executable='gz_twin_follower.py', output='screen',
             condition=IfCondition(use_twin),
             parameters=[real_cfg, wall_time]),
        Node(package='coast_guard_sim', executable='gz_twin_sync.py', output='screen',
             condition=IfCondition(use_twin),
             parameters=[common, wall_time, {'pose_topic': '/robot/pose_aruco'}]),
    ]

    cam_tune_cmd = PythonExpression([
        "'v4l2-ctl -d ' + '", LaunchConfiguration('video_device'), "' + "
        "(' -c focus_automatic_continuous=0' if '", LaunchConfiguration('disable_autofocus'), "' == 'true' else ' -c focus_automatic_continuous=1') + "
        "(' -c focus_absolute=' + '", LaunchConfiguration('manual_focus'), "' if ('", LaunchConfiguration('disable_autofocus'), "' == 'true' and int('", LaunchConfiguration('manual_focus'), "') >= 0) else '') + "
        "' -c exposure_dynamic_framerate=0 -c sharpness=200' + "
        "(' -c auto_exposure=1 -c exposure_time_absolute=' + '", LaunchConfiguration('manual_exposure'),
        "' if int('", LaunchConfiguration('manual_exposure'), "') > 0 else ' -c auto_exposure=3')"
    ])
    tune_camera = ExecuteProcess(
        cmd=['bash', '-c', cam_tune_cmd],
        condition=IfCondition(use_camera),
        output='screen')

    use_v4l2_cond = IfCondition(PythonExpression([
        "'", use_camera, "' == 'true' and '", direct_camera, "' != 'true'"
    ]))
    use_direct_cam_expr = ParameterValue(
        PythonExpression(["'", use_camera, "' == 'true' and '", direct_camera, "' == 'true'"]),
        value_type=bool,
    )

    camera_nodes = [
        TimerAction(period=4.0, actions=[tune_camera]),
        Node(package='v4l2_camera', executable='v4l2_camera_node', name='real_overhead_camera',
             output='screen', condition=use_v4l2_cond,
             parameters=[wall_time, {
                 'video_device': LaunchConfiguration('video_device'),
                 'pixel_format': 'YUYV',
                 'output_encoding': 'bgr8',
                 'image_size': [1280, 720],
                 'time_per_frame': [1, 30],
             }],
             remappings=[('image_raw', '/real_camera/image_raw')]),
        Node(package='coast_guard_sim', executable='real_camera_rectifier.py', output='screen',
             parameters=[real_cfg, common, wall_time, {
                 'input_topic': '/real_camera/image_raw',
                 'output_topic': '/overhead_camera/image_raw',
                 'use_compressed': True,
                 'jpeg_quality': 85,
                 'direct_camera': use_direct_cam_expr,
                 'video_device': LaunchConfiguration('video_device'),
                 'pixel_format': LaunchConfiguration('pixel_format'),
                 'camera_width': ParameterValue(LaunchConfiguration('camera_width'), value_type=int),
                 'camera_height': ParameterValue(LaunchConfiguration('camera_height'), value_type=int),
                 'camera_fps': ParameterValue(LaunchConfiguration('camera_fps'), value_type=int),
                 'use_calibration': ParameterValue(LaunchConfiguration('use_calibration'), value_type=bool),
                 'calib_file': LaunchConfiguration('calib_file'),
             }]),
    ]

    core_nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}, wall_time]),
        Node(package='coast_guard_sim', executable='course_markers.py', output='screen',
             parameters=[common, wall_time, {'pose_topic': '/robot/pose_aruco'}]),
        Node(package='coast_guard_sim', executable='aruco_tracker.py', output='screen',
             parameters=[real_cfg, common, wall_time, {
                 'publish_tf': True,
                 'auto_calibrate_yaw': False,
                 'use_compressed': True,
                 'use_imu_yaw': ParameterValue(LaunchConfiguration('use_imu_fusion'), value_type=bool),
             }]),
        Node(package='coast_guard_sim', executable='object_detector.py', output='screen',
             parameters=[real_cfg, common, wall_time, {
                 'show_gui': ParameterValue(LaunchConfiguration('webcam_window'), value_type=bool),
                 'pose_topic': '/robot/pose_aruco',
                 'use_compressed': True,
             }]),
        Node(package='coast_guard_sim', executable='mission_manager.py', output='screen',
             parameters=[common, wall_time, {'pose_topic': '/robot/pose_aruco'}]),
        Node(package='coast_guard_sim', executable='image_capture.py', output='screen',
             parameters=[common, wall_time, {
                 'pose_topic': '/robot/pose_aruco',
                 'capture_dir': LaunchConfiguration('capture_dir'),
                 'use_compressed': True,
             }]),
        Node(package='coast_guard_sim', executable='gate_navigator.py', output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'auto'"])),
             parameters=[real_cfg, common, wall_time, {
                 'pose_topic': '/robot/pose_aruco',
                 'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool),
                 'use_gt_fallback': False,
                 'allow_blind_start_pose': False,
             }]),
        Node(package='coast_guard_sim', executable='esp32_bridge.py', output='screen',
             condition=IfCondition(use_esp32),
             parameters=[real_cfg, wall_time, {
                 'esp32_ip': LaunchConfiguration('esp32_ip'),
                 'esp32_port': ParameterValue(LaunchConfiguration('esp32_port'), value_type=int),
             }]),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(pkg, 'rviz', 'coast_guard.rviz')],
             parameters=[wall_time]),
    ]

    banner = LogInfo(msg=(
        '[COAST_GUARD_REAL_TWIN] Kamera=/real_camera/image_raw -> /overhead_camera/image_raw | '
        'Pose=/robot/pose_aruco (+IMU) | Motor+LED=ESP32 UDP | Gazebo Twin aktif'
    ))

    return LaunchDescription(args + [
        banner,
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               [pkg_parent, ':', os.path.dirname(robot_pkg), ':',
                                EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')]),
        gz_sim,
        TimerAction(period=3.0, actions=[spawn_robot]),
    ] + camera_nodes + core_nodes + twin_nodes)
