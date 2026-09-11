#!/usr/bin/env bash
# Build and use the Ubuntu 22.04 / ROS 2 Humble development container.
#
# Usage:
#   scripts/humble_container.sh build          # build the image
#   scripts/humble_container.sh test           # colcon build + colcon test inside
#   scripts/humble_container.sh shell          # interactive shell inside
#
# The repo is bind-mounted read-write at /ws, but colcon writes its build and
# install trees to the container-only volume /humble_build, so the host's
# Jazzy build/ and install/ directories are never touched.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
IMAGE="rescue-ugv/humble-dev:22.04"
CMD="${1:-shell}"

run_in_container() {
  docker run --rm -i \
    -v "${REPO_ROOT}:/ws" \
    -w /ws \
    "${IMAGE}" \
    bash -lc "$1"
}

case "${CMD}" in
  build)
    docker build -f "${REPO_ROOT}/docker/humble.Dockerfile" -t "${IMAGE}" "${REPO_ROOT}"
    ;;
  test)
    run_in_container '
      set -e
      source /opt/ros/humble/setup.bash
      colcon build --build-base "$COLCON_BUILD_BASE" --install-base "$COLCON_INSTALL_BASE" \
        --packages-select capstone_terrain capstone_bringup capstone_people
      colcon test --build-base "$COLCON_BUILD_BASE" --install-base "$COLCON_INSTALL_BASE" \
        --packages-select capstone_terrain capstone_people
      colcon test-result --test-result-base "$COLCON_BUILD_BASE" --verbose
    '
    ;;
  shell)
    docker run --rm -it \
      -v "${REPO_ROOT}:/ws" -w /ws "${IMAGE}" bash
    ;;
  *)
    echo "usage: $0 {build|test|shell}" >&2
    exit 2
    ;;
esac
