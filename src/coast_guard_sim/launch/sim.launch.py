"""Launch simulasi lapangan Coast Guard (Gazebo Harmonic + RViz2) untuk robot beroda robot_dt14.

Argumen:
  localization:=aruco|ground_truth   sumber pose untuk navigator (default aruco)
  mode:=auto|manual                  auto = navigator otonom; manual = teleop (tanpa navigator)
  auto_start:=true|false             mulai misi otomatis setelah pose valid
  rviz:=true|false   gui:=true|false (gui=false -> Gazebo tanpa jendela)
  capture_dir:=~/coast_guard_captures
"""
import os
import re
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable,
                            TimerAction)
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

    course_file = os.path.join(pkg, 'config', 'course.yaml')
    course = Course(course_file)
    world_file = generate(course_file, '/tmp/coast_guard_sim/coast_guard_field.sdf', pkg)

    # ---- URDF robot milik robot_dt14, marker AprilTag diganti ArUco ----
    with open(os.path.join(robot_pkg, 'urdf', 'robot_ros.urdf'), 'r', encoding='utf-8') as f:
        robot_description = f.read()
    robot_description, n = re.subn(
        r'<mesh filename="package://robot_dt14/meshes/markers/apriltag_3\.dae"\s+scale="[^"]*"\s*/>',
        '<mesh filename="package://coast_guard_sim/meshes/markers/aruco_robot.dae" '
        f'scale="{course.robot_marker_size} {course.robot_marker_size} {course.robot_marker_size}"/>',
        robot_description)
    if n != 1:
        print('[coast_guard_sim] PERINGATAN: marker AprilTag di robot_ros.urdf tidak ditemukan; '
              'pakai localization:=ground_truth atau tempel marker ArUco manual.')

    # ---- argumen ----
    args = [
        DeclareLaunchArgument('localization', default_value='ground_truth'),
        DeclareLaunchArgument('mode', default_value='auto'),
        DeclareLaunchArgument('auto_start', default_value='false',
                              description='false = tampilkan semua di layar dulu, tekan ENTER/start untuk jalan'),
        DeclareLaunchArgument('webcam_window', default_value='true',
                              description='true = buka floating OpenCV window terpisah'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('capture_dir', default_value='~/coast_guard_captures'),
        DeclareLaunchArgument('use_esp32', default_value='false',
                              description='true = kirim /cmd_vel & /robot/led_status ke ESP32 fisik (mirror simulasi)'),
        DeclareLaunchArgument('esp32_ip', default_value='192.168.0.50'),
        DeclareLaunchArgument('esp32_port', default_value='8888'),
    ]
    localization = LaunchConfiguration('localization')
    use_aruco = PythonExpression(["'", localization, "' == 'aruco'"])
    pose_topic = PythonExpression(["'/robot/pose_aruco' if '", localization, "' == 'aruco' else '/robot/pose_gt'"])
    gz_flags = PythonExpression(["'-r ' + ('' if '", LaunchConfiguration('gui'), "' == 'true' else '-s ')"])

    sim_time = {'use_sim_time': True}
    common = {'course_file': course_file}

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'),
                                                   'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': [gz_flags, world_file]}.items())

    # robot start di sisi KANAN objek biru bulat (no.13), menghadap utara
    wx, wy = course.map_to_world(course.start_pose[0], course.start_pose[1])
    spawn_robot = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'robot', '-string', robot_description,
                   '-x', f'{wx:.4f}', '-y', f'{wy:.4f}', '-z', '0.045',
                   '-Y', f'{course.start_pose[2]:.5f}'])

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}, sim_time]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge', output='screen',
             parameters=[{'config_file': os.path.join(pkg, 'config', 'bridge.yaml')}]),
        Node(package='coast_guard_sim', executable='course_markers.py', output='screen',
             parameters=[common, sim_time]),
        Node(package='coast_guard_sim', executable='object_detector.py', output='screen',
             parameters=[common, sim_time, {
                 'show_gui': ParameterValue(LaunchConfiguration('webcam_window'), value_type=bool),
                 'pose_topic': pose_topic}]),
        # ground-truth selalu jalan (untuk kalibrasi & pembanding); TF hanya jika localization=ground_truth
        Node(package='coast_guard_sim', executable='gt_pose.py', output='screen',
             parameters=[common, sim_time,
                         {'publish_tf': ParameterValue(PythonExpression(["not ", use_aruco]), value_type=bool)}]),
        Node(package='coast_guard_sim', executable='aruco_tracker.py', output='screen',
             parameters=[common, sim_time, {'publish_tf': ParameterValue(use_aruco, value_type=bool)}]),
        Node(package='coast_guard_sim', executable='mission_manager.py', output='screen',
             parameters=[common, sim_time, {'pose_topic': pose_topic}]),
        Node(package='coast_guard_sim', executable='image_capture.py', output='screen',
             parameters=[common, sim_time, {'pose_topic': pose_topic,
                                            'capture_dir': LaunchConfiguration('capture_dir')}]),
        Node(package='coast_guard_sim', executable='gate_navigator.py', output='screen',
             condition=IfCondition(PythonExpression(["'", LaunchConfiguration('mode'), "' == 'auto'"])),
             parameters=[common, sim_time, {
                 'pose_topic': pose_topic,
                 'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2', output='screen',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', os.path.join(pkg, 'rviz', 'coast_guard.rviz')],
             parameters=[sim_time]),
        Node(package='coast_guard_sim', executable='esp32_bridge.py', output='screen',
             condition=IfCondition(LaunchConfiguration('use_esp32')),
             parameters=[{'use_sim_time': False,
                          'esp32_ip': LaunchConfiguration('esp32_ip'),
                          'esp32_port': ParameterValue(LaunchConfiguration('esp32_port'), value_type=int)}]),
    ]

    return LaunchDescription(args + [
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               [pkg_parent, ':', os.path.dirname(robot_pkg), ':', EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value='')]),
        gz_sim,
        TimerAction(period=3.0, actions=[spawn_robot]),
    ] + nodes)
