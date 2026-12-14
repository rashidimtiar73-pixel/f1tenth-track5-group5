#!/usr/bin/env bash
set -e

PROJ_DIR="/home/user/.gemini/antigravity/scratch/f1tenth_track5_project"
MODE="${1:-test1}" # test1 (10-lap stability) or test2 (fastest lap)
CSV_PATH="${2:-$PROJ_DIR/waypoints/smoothed_path.csv}"
MAX_LAPS="${3:-0}"

export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/user/autodrive_ws/venv/bin/activate
source /home/user/autodrive_ws/install/setup.bash

if [[ ! -f "$CSV_PATH" ]]; then
  echo "ERROR: Smoothed waypoints not found at: $CSV_PATH"
  exit 1
fi

if [[ "$MODE" == "test2" || "$MODE" == "--fast" ]]; then
  PARAMS_FILE="$PROJ_DIR/config/track5_pid_test2.yaml"
  BAG_NAME="$PROJ_DIR/rosbags/track5_test2_fastest_lap_$(date +%Y%m%d_%H%M%S)"
  echo "Running TEST 2 (Fastest Lap) with $PARAMS_FILE"
else
  PARAMS_FILE="$PROJ_DIR/config/track5_pid_test1.yaml"
  BAG_NAME="$PROJ_DIR/rosbags/track5_test1_10laps_$(date +%Y%m%d_%H%M%S)"
  echo "Running TEST 1 (10-Lap Stability) with $PARAMS_FILE"
fi

mkdir -p "$PROJ_DIR/rosbags"

ros2 bag record -o "$BAG_NAME" \
  /autodrive/f1tenth_1/lidar \
  /autodrive/f1tenth_1/ips \
  /autodrive/f1tenth_1/imu \
  /autodrive/f1tenth_1/throttle_command \
  /autodrive/f1tenth_1/steering_command \
  /smoothed_path \
  /tf /tf_static &
BAG_PID=$!

cleanup() {
  kill -INT "$BAG_PID" 2>/dev/null || true
  wait "$BAG_PID" 2>/dev/null || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_1/throttle_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
  ros2 topic pub -t 3 -r 10 /autodrive/f1tenth_1/steering_command std_msgs/msg/Float32 "{data: 0.0}" >/dev/null 2>&1 || true
}
trap cleanup EXIT

ros2 run f1tenth_pid_controller pid_controller_node --ros-args \
  --params-file "$PARAMS_FILE" \
  -p path_source:=csv \
  -p path_csv:="$CSV_PATH" \
  -p max_laps:="$MAX_LAPS" \
  -p debug_logging:=false
