#!/usr/bin/env bash
# Build the ROS 2 packages from the repo root. colcon's folders get their own
# names so they don't mix with the plain CMake build in build/.
set -euo pipefail
cd "$(dirname "$0")/.."
colcon --log-base log_ros build --base-paths ros2 --build-base build_ros --install-base install_ros \
  --cmake-args -DCMAKE_BUILD_TYPE=Release "$@"
echo
echo "Built. Now run:  source install_ros/setup.bash && ros2 launch cfp_ros demo.launch.py"
