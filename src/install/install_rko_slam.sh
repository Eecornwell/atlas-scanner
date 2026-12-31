#!/bin/bash
# Install rko_slam dependencies and build
# Run this script from a terminal with sudo access:
#   bash ~/atlas_ws/src/atlas-scanner/src/install/install_rko_slam.sh

set -e
ATLAS_WS="$HOME/atlas_ws"

echo "=== Installing GCC 12 and dependencies ==="
sudo apt-get install -y gcc-12 g++-12

echo "=== Building rko_slam ==="
source /opt/ros/humble/setup.bash
source "$ATLAS_WS/install/setup.bash"

colcon build \
    --base-paths "$ATLAS_WS" \
    --packages-select rko_slam \
    --cmake-args \
        "-DCMAKE_PREFIX_PATH=$ATLAS_WS/install/nanoflann;$ATLAS_WS/install/yaml-cpp-0.8;/opt/ros/humble" \
        "-DCMAKE_C_COMPILER=gcc-12" \
        "-DCMAKE_CXX_COMPILER=g++-12"

echo "=== rko_slam built successfully ==="
echo "Source the workspace and test with:"
echo "  source $ATLAS_WS/install/setup.bash"
echo "  ros2 launch rko_slam slam.launch.py --show-args"
