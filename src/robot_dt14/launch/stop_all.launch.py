#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import ExecuteProcess, LogInfo


STOP_COMMAND = r'''
set +e

echo
echo "========================================"
echo " STOPPING DIGITAL TWIN + ROBOT REAL"
echo "========================================"

echo "[1/5] Menonaktifkan navigation..."
timeout 3 ros2 service call \
  /navigation/enable \
  std_srvs/srv/SetBool \
  "{data: false}" \
  >/dev/null 2>&1 || true

echo "[2/5] Mengirim command STOP..."

for topic in \
  /cmd_vel_nav \
  /cmd_vel_gz \
  /cmd_vel_real \
  /cmd_vel
do
  timeout 2 ros2 topic pub \
    "$topic" \
    geometry_msgs/msg/Twist \
    "{linear: {x: 0.0}, angular: {z: 0.0}}" \
    --once \
    >/dev/null 2>&1 || true
done

echo "[3/5] Menghentikan proses secara normal..."

pkill -TERM -f '[r]un_all_real_test.sh' || true
pkill -TERM -f '[r]un_ground_truth_sim.sh' || true
pkill -TERM -f '[r]un_real_closed_loop.sh' || true
pkill -TERM -f '[r]eal_closed_loop.launch.py' || true
pkill -TERM -f '[g]azebo_real_follower.py' || true
pkill -TERM -f '[p]ath_controller.py' || true
pkill -TERM -f '[c]md_vel_real_corrector.py' || true
pkill -TERM -f '[e]sp32_udp_bridge.py' || true
pkill -TERM -f '[g]azebo_pose_sync.py' || true
pkill -TERM -f '[a]star_planner.py' || true
pkill -TERM -f '[o]verhead_tracker.py' || true
pkill -TERM -f '[v]4l2_camera_node' || true
pkill -TERM -f '[p]arameter_bridge' || true
pkill -TERM -f '[r]viz2' || true
pkill -TERM -f '[g]z sim' || true
pkill -TERM -f '[r]uby.*gz' || true

sleep 2

echo "[4/5] Memaksa proses yang masih hidup berhenti..."

pkill -KILL -f '[r]un_all_real_test.sh' || true
pkill -KILL -f '[r]un_ground_truth_sim.sh' || true
pkill -KILL -f '[r]un_real_closed_loop.sh' || true
pkill -KILL -f '[r]eal_closed_loop.launch.py' || true
pkill -KILL -f '[g]azebo_real_follower.py' || true
pkill -KILL -f '[p]ath_controller.py' || true
pkill -KILL -f '[c]md_vel_real_corrector.py' || true
pkill -KILL -f '[e]sp32_udp_bridge.py' || true
pkill -KILL -f '[g]azebo_pose_sync.py' || true
pkill -KILL -f '[a]star_planner.py' || true
pkill -KILL -f '[o]verhead_tracker.py' || true
pkill -KILL -f '[v]4l2_camera_node' || true
pkill -KILL -f '[p]arameter_bridge' || true
pkill -KILL -f '[r]viz2' || true
pkill -KILL -f '[g]z sim' || true
pkill -KILL -f '[r]uby.*gz' || true

echo "[5/5] Pemeriksaan akhir..."

REMAINING="$(pgrep -af \
'run_all_real_test|run_ground_truth_sim|run_real_closed_loop|real_closed_loop.launch.py|gazebo_real_follower.py|path_controller.py|cmd_vel_real_corrector.py|esp32_udp_bridge.py|gazebo_pose_sync.py|astar_planner.py|overhead_tracker.py|v4l2_camera_node|parameter_bridge|rviz2|gz sim' \
|| true)"

if [ -z "$REMAINING" ]; then
  echo
  echo "Semua proses berhasil dihentikan."
else
  echo
  echo "Masih ada proses berikut:"
  echo "$REMAINING"
fi

echo "========================================"
'''


def generate_launch_description():
    return LaunchDescription([
        LogInfo(
            msg='Menjalankan emergency stop digital twin dan robot real...'
        ),

        ExecuteProcess(
            cmd=[
                'bash',
                '-lc',
                STOP_COMMAND,
            ],
            output='screen',
        ),
    ])
