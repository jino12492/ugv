#!/usr/bin/env bash

set -u

failed=0

check_command() {
  if command -v "$1" >/dev/null 2>&1; then
    printf '[OK] command: %s\n' "$1"
  else
    printf '[FAIL] command not found: %s\n' "$1"
    failed=1
  fi
}

check_command ros2

if [[ "${ROS_DISTRO:-}" == "humble" ]]; then
  printf '[OK] ROS_DISTRO: humble\n'
else
  printf '[FAIL] ROS_DISTRO is "%s" (expected "humble")\n' "${ROS_DISTRO:-not sourced}"
  failed=1
fi

if [[ -e /dev/ttylimo ]]; then
  printf '[OK] chassis device: /dev/ttylimo\n'
else
  printf '[FAIL] chassis device not found: /dev/ttylimo\n'
  printf '       Check with: ls -l /dev/ttylimo /dev/ttyUSB* 2>/dev/null\n'
  failed=1
fi

if command -v ros2 >/dev/null 2>&1 && ros2 pkg prefix limo_base >/dev/null 2>&1; then
  printf '[OK] ROS package: limo_base\n'
else
  printf '[FAIL] ROS package not found: limo_base\n'
  printf '       Build the workspace and source install/setup.bash.\n'
  failed=1
fi

if (( failed != 0 )); then
  printf '\nPreflight failed. Do not send a motion command yet.\n'
  exit 1
fi

printf '\nPreflight passed. Keep the wheels off the ground for the first test.\n'
printf 'Driver: ros2 launch limo_base limo_base.launch.py port_name:=ttylimo\n'
printf 'Teleop: ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel\n'
