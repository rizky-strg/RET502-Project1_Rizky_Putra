cmake_minimum_required(VERSION 3.8)
project(robot_dt14)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  camera
  config
  field
  launch
  meshes
  obstacle
  rviz
  target
  textures
  tools
  urdf
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README_DIGITAL_TWIN.md
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/overhead_tracker.py
  scripts/astar_planner.py
  scripts/path_controller.py
  scripts/esp32_udp_bridge.py
  scripts/gazebo_pose_sync.py
  scripts/sim_odom_tf.py
  scripts/gazebo_ground_truth_pose.py
  scripts/gazebo_real_follower.py
  scripts/camera_legacy.py
  scripts/strat_legacy.py
  scripts/imu.py
  scripts/simple_sim_odom_tf.py
  DESTINATION lib/${PROJECT_NAME}
)


# Install node integrasi robot real
install(PROGRAMS
  scripts/cmd_vel_real_corrector.py
  DESTINATION lib/${PROJECT_NAME}
)


# Install ROS 2 launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
