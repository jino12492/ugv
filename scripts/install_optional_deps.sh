#!/usr/bin/env bash
# Optional system dependencies. NOT RUN AUTOMATICALLY.
#
# Nothing in capstone_terrain / capstone_bringup / capstone_people needs any of
# these. They are only required if you want to build or use the extra pieces
# listed below on THIS laptop. Each line says what it unlocks and what was
# actually observed without it.
#
# Read it, then run it deliberately:
#     bash scripts/install_optional_deps.sh
#
# It asks for sudo. It installs nothing else and changes no configuration.
set -euo pipefail

DISTRO="${ROS_DISTRO:-jazzy}"

cat <<'NOTE'
This installs OPTIONAL packages. The terrain pipeline does not need them.

  ros-<distro>-camera-info-manager
      Needed to build the vendored Orbbec/Astra driver at
      /home/a/UGV/src/ros2_astra_camera. Observed failure without it:
        CMake Error at CMakeLists.txt:19 (find_package):
          Could not find a package configuration file provided by
          "camera_info_manager"
      NOTE: astra_camera's package.xml does NOT declare this dependency, so
      `rosdep install` will not pull it in. That is a bug in the vendor
      package, not in your setup.

  ros-<distro>-image-publisher
      Also required by astra_camera and also missing here.

  ros-<distro>-depth-image-proc
      Not used by this project (we do our own depth projection so we can
      control the unit and validity handling), but handy for comparison.

  ros-<distro>-grid-map-msgs
      Only needed if you later want to revisit FastDEM as a mapping backend,
      or publish grid_map_msgs/GridMap instead of our elevation cloud.

NOT covered here:
  * ydlidar_ros2_driver needs the external YDLidar-SDK ("ydlidar_sdk"), which
    is built and installed separately from its own upstream repository.
  * robot_localization does NOT need to be built from the vendored source on
    Jazzy: ros-jazzy-robot-localization is already installed and works. The
    vendored copy is Humble-era and fails to link against Jazzy's
    yaml_cpp_vendor.
NOTE

read -r -p "Proceed with apt install? [y/N] " reply
case "${reply}" in
  [yY]) ;;
  *) echo "aborted; nothing was installed"; exit 0 ;;
esac

sudo apt-get update
sudo apt-get install -y \
  "ros-${DISTRO}-camera-info-manager" \
  "ros-${DISTRO}-image-publisher" \
  "ros-${DISTRO}-depth-image-proc" \
  "ros-${DISTRO}-grid-map-msgs"

echo "done. Nothing else was changed."
