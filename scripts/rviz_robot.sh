#!/bin/bash
# Launch RViz2 pointed at the robot over WiFi.
# Run this on your laptop while the robot is running.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

source /opt/ros/jazzy/setup.bash

export FASTRTPS_DEFAULT_PROFILES_FILE="$SCRIPT_DIR/fastdds_robot_peer.xml"
export ROS_DOMAIN_ID=0

echo "[rviz_robot] Waiting for robot topics..."
sleep 2
echo "[rviz_robot] Available topics:"
ros2 topic list 2>/dev/null
echo ""
echo "[rviz_robot] Launching RViz2..."
ros2 run rviz2 rviz2 -d "$SCRIPT_DIR/robot.rviz"
