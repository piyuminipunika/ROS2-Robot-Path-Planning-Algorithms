#!/usr/bin/env bash

set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

cd "$ROOT"

echo "=========================================="
echo "    RoboPath Lab - A* Installer V1.0"
echo "    ROS 2 Jazzy + Gazebo Harmonic"
echo "=========================================="

# Check operating system

source /etc/os-release

if [[ "$ID" != "ubuntu" || "$VERSION_ID" != "24.04" ]]; then
    echo "ERROR: Ubuntu 24.04 is required."
    exit 1
fi

# Check ROS 2 Jazzy

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ERROR: Please install ROS 2 Jazzy first."
    exit 1
fi

source /opt/ros/jazzy/setup.bash

# Install required tools

echo "[1/5] Installing required tools..."

sudo apt update

sudo apt install -y \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-matplotlib \
    python3-tk \
    ros-jazzy-ros-gz \
    gnome-terminal \
    zenity \
    xdg-utils

# Configure rosdep

echo "[2/5] Configuring rosdep..."

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update

# Install ROS dependencies

echo "[3/5] Installing ROS dependencies..."

rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro jazzy \
    -y

# Build workspace

echo "[4/5] Building A* workspace..."

colcon build --symlink-install --base-paths src

source install/setup.bash

# Prepare results directory

echo "[5/5] Preparing simulation..."

mkdir -p "$HOME/.local/share/robopath/astar_results"

echo ""
echo "=========================================="
echo "       INSTALLATION SUCCESSFUL"
echo "=========================================="
echo ""
echo "A* workspace is ready."
echo ""
