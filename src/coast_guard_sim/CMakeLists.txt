cmake_minimum_required(VERSION 3.8)
project(coast_guard_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes rviz textures tools worlds
  DESTINATION share/${PROJECT_NAME})

# course_lib.py ikut dipasang di share/ agar launch file bisa meng-import-nya
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS)

install(PROGRAMS
  scripts/course_lib.py
  scripts/aruco_tracker.py
  scripts/gt_pose.py
  scripts/gate_navigator.py
  scripts/mission_manager.py
  scripts/image_capture.py
  scripts/course_markers.py
  scripts/object_detector.py
  scripts/esp32_bridge.py
  scripts/real_camera_rectifier.py
  scripts/gz_twin_follower.py
  scripts/gz_twin_sync.py
  tools/calibrate_camera.py
  tools/export_printable_marker.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
