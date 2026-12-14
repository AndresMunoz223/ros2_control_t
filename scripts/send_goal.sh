#!/usr/bin/env bash
# Publish one goal pose on /goal_pose (map frame), like RViz's "2D Goal Pose".
# Works from the host (goes through the running amr_image container) or from a
# shell inside the container.
#
#   ./scripts/send_goal.sh X Y [YAW_DEG]      X, Y in metres, yaw in degrees (default 0)
#   ./scripts/send_goal.sh 0.2835 0.2295
#   ./scripts/send_goal.sh 0 0 90

set -euo pipefail

if [[ $# -lt 2 || $# -gt 3 ]]; then
    echo "usage: $0 X Y [YAW_DEG]   (metres, map frame)" >&2
    exit 1
fi

X="$1"; Y="$2"; YAW_DEG="${3:-0}"

# yaw -> quaternion about z
read -r QZ QW < <(python3 -c "import math,sys; h=math.radians(float(sys.argv[1]))/2; print(math.sin(h), math.cos(h))" "${YAW_DEG}")

MSG="{header: {frame_id: map}, pose: {position: {x: ${X}, y: ${Y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${QZ}, w: ${QW}}}}"
CMD="ros2 topic pub --once -w 1 /goal_pose geometry_msgs/msg/PoseStamped \"${MSG}\""

echo "goal -> x=${X} m  y=${Y} m  yaw=${YAW_DEG} deg"

if [[ -f /.dockerenv ]]; then
    source /opt/ros/jazzy/setup.bash
    eval "${CMD}"
else
    docker exec amr_image bash -c "source /opt/ros/jazzy/setup.bash && ${CMD}"
fi
