#!/bin/bash
set -e

if [ $# -lt 1 ]; then
  echo "Usage: $0 <params.yaml> [bag_prefix] [max_laps]"
  exit 1
fi

PARAMS="$1"
BAG_PREFIX="${2:-track2_pid_run}"
MAX_LAPS="${3:-0}"
PROJ="/home/user/.gemini/antigravity/scratch/f1tenth_track2_project"
BAG_DIR="$PROJ/rosbags/${BAG_PREFIX}_$(date +%Y%m%d_%H%M%S)"

export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/user/autodrive_ws/venv/bin/activate
source /home/user/autodrive_ws/install/setup.bash

ros2 bag record -o "$BAG_DIR" \
  /tf \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/ips \
  /autodrive/f1tenth_1/imu \
  /autodrive/f1tenth_1/steering_command \
  /autodrive/f1tenth_1/throttle_command > "$PROJ/docs/${BAG_PREFIX}_bag.log" 2>&1 &
BAG_PID=$!

cleanup() {
  ros2 topic pub --once /autodrive/f1tenth_1/throttle_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub --once /autodrive/f1tenth_1/steering_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  if kill -0 "$BAG_PID" 2>/dev/null; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 1.5
if [ "$MAX_LAPS" -gt 0 ]; then
  ros2 run f1tenth_pid_controller pid_controller_node --ros-args --params-file "$PARAMS" -p max_laps:="$MAX_LAPS"
else
  ros2 run f1tenth_pid_controller pid_controller_node --ros-args --params-file "$PARAMS"
fi
