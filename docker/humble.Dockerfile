# Ubuntu 22.04 / ROS 2 Humble development container.
#
# WHY: the laptop runs Ubuntu 24.04 / ROS 2 Jazzy, while the LIMO Pro vendor
# workspace in this repo is documented against ROS 2 Humble (Ubuntu 22.04).
# The laptop's /opt/ros/humble tree is a broken leftover (python3.10 against a
# python3.12 host), so this container is the Humble build/test environment.
#
# NOTE ON ARCHITECTURE: this image is built for the laptop's architecture
# (x86_64). The LIMO Pro's CPU architecture is NOT confirmed. A successful
# build here is NOT evidence of a successful build on the robot.
FROM ros:humble-ros-base

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential \
      libeigen3-dev \
      python3-colcon-common-extensions \
      python3-pytest \
      ros-humble-tf2-ros \
      ros-humble-tf2-eigen \
      ros-humble-tf2-geometry-msgs \
      ros-humble-sensor-msgs \
      ros-humble-nav-msgs \
      ros-humble-visualization-msgs \
      ros-humble-diagnostic-msgs \
      ros-humble-vision-msgs \
      ros-humble-cv-bridge \
      ros-humble-grid-map-msgs \
      ros-humble-depth-image-proc \
      ros-humble-rviz2 \
      ros-humble-tf2-tools \
    && rm -rf /var/lib/apt/lists/*

# Build artefacts are kept OUT of the mounted source tree so the host's
# Jazzy build/ and install/ directories are never clobbered.
ENV COLCON_BUILD_BASE=/humble_build/build \
    COLCON_INSTALL_BASE=/humble_build/install
RUN mkdir -p /humble_build && chmod 0777 /humble_build

WORKDIR /ws
CMD ["bash"]
