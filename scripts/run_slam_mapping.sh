#!/bin/bash
set -e

export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/user/autodrive_ws/venv/bin/activate
source /home/user/autodrive_ws/install/setup.bash

PROJ="/home/user/.gemini/antigravity/scratch/f1tenth_track2_project"
PARAMS="/home/user/autodrive_ws/src/f1tenth_global_planner/config/mapper_params_online_async.yaml"
BAG_DIR="$PROJ/rosbags/track2_mapping_$(date +%Y%m%d_%H%M%S)"
MAP_OUT="$PROJ/maps/Track2_Map"

rm -f "$PROJ/maps/Track2_Map.pgm" "$PROJ/maps/Track2_Map.yaml" "$PROJ/maps/start_pose.json"

ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$PARAMS" use_sim_time:=false > "$PROJ/docs/slam_toolbox.log" 2>&1 &
SLAM_PID=$!

ros2 bag record -o "$BAG_DIR" \
  /tf \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/ips \
  /autodrive/f1tenth_1/imu \
  /autodrive/f1tenth_1/steering_command \
  /autodrive/f1tenth_1/throttle_command > "$PROJ/docs/mapping_bag.log" 2>&1 &
BAG_PID=$!

cleanup() {
  ros2 topic pub --once /autodrive/f1tenth_1/throttle_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub --once /autodrive/f1tenth_1/steering_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  if kill -0 "$BAG_PID" 2>/dev/null; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
  fi
  if kill -0 "$SLAM_PID" 2>/dev/null; then
    kill -INT "$SLAM_PID" 2>/dev/null || true
    wait "$SLAM_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

sleep 3
echo "Launching SLAM Explorer on Track 2 (target: 2 laps)..."
python3 "$PROJ/scripts/slam_explorer.py"

echo "Saving slam_toolbox map to $MAP_OUT ..."
ros2 run nav2_map_server map_saver_cli -f "$MAP_OUT" || true
sleep 1
echo "Track 2 SLAM Mapping complete! Bag: $BAG_DIR"
