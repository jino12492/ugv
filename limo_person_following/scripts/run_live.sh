#!/bin/bash
set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
WS_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"

echo "================================================="
echo " WARNING: Starting LIMO Person Following LIVE Mode!"
echo " Output Velocity: /cmd_vel"
echo " Physical Motion: ENABLED"
echo "================================================="

if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
else
    echo "Error: Workspace setup.bash not found in $WS_DIR/install/"
    echo "Please build the workspace first with: colcon build"
    exit 1
fi

ros2 launch limo_person_following person_follow_live.launch.py
