#!/bin/bash
set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
WS_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"

echo "================================================="
echo " Starting LIMO Person Following in DRY-RUN Mode "
echo " Output Velocity: /person_follow/debug_cmd_vel"
echo " Physical Motion: DISABLED"
echo "================================================="

if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
else
    echo "Error: Workspace setup.bash not found in $WS_DIR/install/"
    echo "Please build the workspace first with: colcon build"
    exit 1
fi

ros2 launch limo_person_following person_follow_dry_run.launch.py
