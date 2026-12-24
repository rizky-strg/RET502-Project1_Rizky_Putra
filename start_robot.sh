#!/usr/bin/env bash
# Skrip cepat untuk menjalankan robot kapan pun Anda siap
source /opt/ros/jazzy/setup.bash
echo "Mengirim perintah START ke robot..."
ros2 topic pub --once /mission/command std_msgs/msg/String "{data: start}"
echo "Robot mulai bergerak!"
