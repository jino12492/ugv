#!/bin/bash
set -e

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"
WS_DIR="$(dirname "$(dirname "$SCRIPT_DIR")")"

echo "================================================="
echo " Starting RViz for LIMO Person Following"
echo "================================================="

if [ -f "$WS_DIR/install/setup.bash" ]; then
    source "$WS_DIR/install/setup.bash"
else
    echo "Error: Workspace setup.bash not found in $WS_DIR/install/"
    exit 1
fi

ros2 run rviz2 rviz2 -d /home/agilex/ugv_ws/limo_person_following/rviz/person_following.rviz
