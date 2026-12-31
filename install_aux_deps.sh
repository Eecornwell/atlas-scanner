#!/bin/bash
set -e

echo "=== Atlas Scanner Auxiliary Installation ==="
echo "This script installs calibration tools and additional packages"
echo "WARNING: Do NOT run this script with sudo. It will prompt for sudo when needed."
echo ""

if [ "$EUID" -eq 0 ]; then
  echo "ERROR: Please do not run this script as root or with sudo"
  exit 1
fi

# Ensure we're in the correct location
if [ ! -f "$HOME/atlas_ws/src/atlas-scanner/install_aux_deps.sh" ]; then
  echo "ERROR: This script must be run from ~/atlas_ws/src/atlas-scanner/"
  echo "Please ensure the repository is cloned to ~/atlas_ws/src/atlas-scanner"
  exit 1
fi

# Build Sophus for calibration visualization
cd ~/atlas_ws
if [ ! -d "Sophus" ]; then
  git clone https://github.com/strasdat/Sophus.git
fi
cd Sophus
git reset --hard 'd0b7315a0d90fc6143defa54596a3a95d9fa10ec'
mkdir -p build && cd build
cmake .. -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
make -j2

# Install Sophus (system-wide installation)
sudo make install
sudo ldconfig

# Clone RKO LIO ROS package
cd ~/atlas_ws/src
if [ ! -d "rko_lio" ]; then
  git clone https://github.com/PRBonn/rko_lio.git
fi
cd ~/atlas_ws/src/rko_lio
git reset --hard '500d61627a72e6a40fd18574a6d45fe836afc623'

# ── rko_slam: loop closure on top of rko_lio ────────────────────────────────
# Requires GCC 12 (C++20 atomic shared_ptr) and two dependencies not in Ubuntu 22.04:
#   nanoflann 1.5.1 and yaml-cpp 0.8 (built into atlas_ws/install/)
echo "Installing GCC 12 for rko_slam (C++20 support)..."
sudo apt-get install -y gcc-12 g++-12

# Build nanoflann 1.5.1
if [ ! -f "$HOME/atlas_ws/install/nanoflann/share/nanoflann/cmake/nanoflannConfig.cmake" ]; then
  echo "Building nanoflann 1.5.1..."
  cd /tmp
  git clone --depth 1 --branch v1.5.1 https://github.com/jlblancoc/nanoflann.git nanoflann_build
  cd nanoflann_build && mkdir build && cd build
  cmake .. -DCMAKE_INSTALL_PREFIX="$HOME/atlas_ws/install/nanoflann" \
           -DNANOFLANN_BUILD_EXAMPLES=OFF -DNANOFLANN_BUILD_TESTS=OFF \
           -DCMAKE_POLICY_VERSION_MINIMUM=3.5
  cmake --install .
  rm -rf /tmp/nanoflann_build
fi

# Build yaml-cpp 0.8
if [ ! -f "$HOME/atlas_ws/install/yaml-cpp-0.8/lib/cmake/yaml-cpp/yaml-cpp-config.cmake" ]; then
  echo "Building yaml-cpp 0.8.0..."
  cd /tmp
  git clone --depth 1 --branch 0.8.0 https://github.com/jbeder/yaml-cpp.git yaml_cpp_build
  cd yaml_cpp_build && mkdir build && cd build
  cmake .. -DCMAKE_INSTALL_PREFIX="$HOME/atlas_ws/install/yaml-cpp-0.8" \
           -DYAML_BUILD_SHARED_LIBS=ON -DYAML_CPP_BUILD_TESTS=OFF \
           -DYAML_CPP_BUILD_TOOLS=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5
  cmake --install .
  rm -rf /tmp/yaml_cpp_build
fi

# Clone rko_slam
cd ~/atlas_ws/src
if [ ! -d "rko_slam" ]; then
  git clone https://github.com/PRBonn/rko_slam.git
fi
# ── End rko_slam dependencies ────────────────────────────────────────────────

# Clone Direct Visual Lidar Calibration ROS package
cd ~/atlas_ws/src
if [ ! -d "direct_visual_lidar_calibration" ]; then
  git clone https://github.com/koide3/direct_visual_lidar_calibration.git --recursive
fi
cd ~/atlas_ws/src/direct_visual_lidar_calibration
git reset --hard '02a0dc039f5509708f384be4ff3228e0ae09352d'

# Fix direct_visual_lidar_calibration for ROS2 Humble
bash ~/atlas_ws/src/atlas-scanner/src/install/fix_dvl_calibration.sh

# Clone (optional) SuperGlue (used for auto calibration which isn't currently recommended in the procedure)
cd ~/atlas_ws/
if [ ! -d "SuperGluePretrainedNetwork" ]; then
  git clone https://github.com/magicleap/SuperGluePretrainedNetwork.git
fi
cd ~/atlas_ws/SuperGluePretrainedNetwork
git reset --hard 'ddcf11f42e7e0732a0c4607648f9448ea8d73590'

# Replace {/home/orion/} with your home path
echo "export PYTHONPATH=\$PYTHONPATH:$HOME/atlas_ws/SuperGluePretrainedNetwork" >> ~/.bashrc
source ~/.bashrc

# Build GTSAM for calibration
cd ~/atlas_ws
if [ ! -d "gtsam" ]; then
  git clone https://github.com/borglab/gtsam
fi
cd gtsam && git checkout 4.2a9
mkdir -p build && cd build
cmake .. -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF \
        -DGTSAM_BUILD_TESTS=OFF \
        -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
        -DGTSAM_USE_SYSTEM_EIGEN=ON \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5
make -j2

# Install GTSAM (system-wide installation)
sudo make install
sudo ldconfig

# Build Ceres for calibration
cd ~/atlas_ws
if [ ! -d "ceres-solver" ]; then
  git clone --recurse-submodules https://github.com/ceres-solver/ceres-solver
fi
cd ceres-solver
git checkout e47a42c2957951c9fafcca9995d9927e15557069
mkdir -p build && cd build
cmake .. -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DUSE_CUDA=OFF -DCMAKE_POLICY_VERSION_MINIMUM=3.5
make -j2

# Install Ceres (system-wide installation)
sudo make install

# Build Iridescence for calibration visualization 
cd ~/atlas_ws
if [ ! -d "iridescence" ]; then
  git clone https://github.com/koide3/iridescence --recursive
fi
cd ~/atlas_ws/iridescence
git reset --hard '839cdc62a9abe0cffa2712b279c14185a34cc4c9'
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
make -j2

# Install Iridescence (system-wide installation)
sudo make install

# Mark non-ROS packages to be ignored by colcon
cd ~/atlas_ws
touch ceres-solver/COLCON_IGNORE gtsam/COLCON_IGNORE iridescence/COLCON_IGNORE \
      Livox-SDK2/COLCON_IGNORE Sophus/COLCON_IGNORE SuperGluePretrainedNetwork/COLCON_IGNORE

# If you extracted the Insta360 SDK zip in the workspace root, also ignore it
if [ -d "Linux_CameraSDK-2.1.1_MediaSDK-3.1.1" ]; then
  touch Linux_CameraSDK-2.1.1_MediaSDK-3.1.1/COLCON_IGNORE
fi

# Copy RViz config with odometry visualization to livox driver (source location for symlink-install)
cp ~/atlas_ws/src/atlas-scanner/src/install/display_point_cloud_ROS2.rviz \
   ~/atlas_ws/src/livox_ros_driver2/config/display_point_cloud_ROS2.rviz

# ── Insta360 SDK stitch binaries ────────────────────────────────────────────
# Builds insta360_capture (per-shot TakePhoto daemon) and insta360_stitch
# (offline .insp -> ERP stitcher) from src/capture/sdk/.
# Requires CameraSDK headers/lib (already installed above) and MediaSDK (apt deb).
# Skip if MediaSDK is not installed -- SDK stitch mode is optional.
if ldconfig -p | grep -q MediaSDK; then
  echo "Building Insta360 SDK binaries (insta360_capture, insta360_stitch)..."
  cd ~/atlas_ws/src/atlas-scanner/src/capture/sdk && bash build.sh
  if [ -f ~/atlas_ws/src/atlas-scanner/src/capture/sdk/build/insta360_capture ] && \
     [ -f ~/atlas_ws/src/atlas-scanner/src/capture/sdk/build/insta360_stitch ]; then
    echo "  ✓ SDK binaries built at src/capture/sdk/build/"
  else
    echo "  ⚠ SDK build failed — check src/capture/sdk/build/ for errors"
  fi
else
  echo "  Skipping Insta360 SDK build (MediaSDK not installed)"
  echo "  To enable SDK stitch mode later:"
  echo "    1. Install MediaSDK: sudo dpkg -i libMediaSDK-dev_*.deb && sudo ldconfig"
  echo "    2. Run: cd ~/atlas_ws/src/atlas-scanner/src/capture/sdk && bash build.sh"
fi

# Final build of all ROS packages (excluding rko_slam which needs a separate build)
cd ~/atlas_ws
source /opt/ros/humble/setup.bash
export ROS_VERSION=2
colcon build --symlink-install --packages-ignore rko_slam \
    --cmake-args \
        "-DCMAKE_PREFIX_PATH=$HOME/atlas_ws/install/nanoflann;$HOME/atlas_ws/install/yaml-cpp-0.8;/opt/ros/humble" \
        "-DCMAKE_C_COMPILER=gcc-12" \
        "-DCMAKE_CXX_COMPILER=g++-12"

# Build rko_slam separately without --symlink-install so ament generates
# the local_setup.bash and other setup files correctly
colcon build --packages-select rko_slam \
    --cmake-args \
        "-DCMAKE_PREFIX_PATH=$HOME/atlas_ws/install/nanoflann;$HOME/atlas_ws/install/yaml-cpp-0.8;/opt/ros/humble" \
        "-DCMAKE_C_COMPILER=gcc-12" \
        "-DCMAKE_CXX_COMPILER=g++-12"
source install/setup.bash

# Replace {/home/orion/} with your home path
export LD_LIBRARY_PATH=$HOME/atlas_ws/install/direct_visual_lidar_calibration/lib:$HOME/atlas_ws/gtsam/build/lib:$HOME/atlas_ws/ceres-solver/build/lib:$HOME/atlas_ws/iridescence/build/lib:$LD_LIBRARY_PATH

echo ""
echo "=== Auxiliary Installation Complete ==="
echo "Your system should now be setup to run this repo's software"
echo "Next, calibrate your system setup using the Calibration doc"
echo ""
echo "SDK stitch mode is always enabled — the ROS camera driver is not used."
echo "The insta360_capture daemon and insta360_stitch binary handle all image capture."
if [ -f ~/atlas_ws/src/atlas-scanner/src/capture/sdk/build/insta360_capture ] && \
   [ -f ~/atlas_ws/src/atlas-scanner/src/capture/sdk/build/insta360_stitch ]; then
  echo "  ✓ SDK binaries are ready at src/capture/sdk/build/"
else
  echo "  ⚠ Not built — install MediaSDK .deb and re-run install_aux_deps.sh"
fi
echo ""
echo "Note: You may want to add the following to your ~/.bashrc:"
echo "export LD_LIBRARY_PATH=$HOME/atlas_ws/install/direct_visual_lidar_calibration/lib:$HOME/atlas_ws/gtsam/build/lib:$HOME/atlas_ws/ceres-solver/build/lib:$HOME/atlas_ws/iridescence/build/lib:\$LD_LIBRARY_PATH"

# ── Install ATLAS desktop launcher ─────────────────────────────────────────
echo ""
echo "Installing ATLAS desktop launcher..."
DESKTOP_FILE="$HOME/.local/share/applications/atlas.desktop"
mkdir -p "$HOME/.local/share/applications"
cat > "$DESKTOP_FILE" << 'EOF'
[Desktop Entry]
Version=1.0
Name=ATLAS
Comment=Automated Terrestrial LiDAR Acquisition System
Exec=/home/orion/atlas_ws/src/atlas-scanner/src/run_gui.sh
Icon=/home/orion/atlas_ws/src/atlas-scanner/assets/media/atlas_icon_256.png
Terminal=false
Type=Application
Categories=Utility;Science;
EOF
# Replace /home/orion with actual home path
sed -i "s|/home/orion|$HOME|g" "$DESKTOP_FILE"
chmod +x "$DESKTOP_FILE"
chmod +x "$HOME/atlas_ws/src/atlas-scanner/src/run_gui.sh"
chmod +x "$HOME/atlas_ws/src/atlas-scanner/src/atlas_fusion_capture.sh"
update-desktop-database "$HOME/.local/share/applications" 2>/dev/null || true

# Also copy to Desktop for easy access
mkdir -p "$HOME/Desktop"
cp "$DESKTOP_FILE" "$HOME/Desktop/ATLAS.desktop"
chmod +x "$HOME/Desktop/ATLAS.desktop"
gio set "$HOME/Desktop/ATLAS.desktop" metadata::trusted true 2>/dev/null || true
echo "  ✓ ATLAS launcher installed (search 'ATLAS' in applications menu)"
