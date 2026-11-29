#!/usr/bin/env bash

set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

cd "$ROOT"

echo "=========================================="
echo " RoboPath Lab - PSO V1.0 Installer"
echo "=========================================="

# 01. Check operating system.

source /etc/os-release

if [[ "$ID" != "ubuntu" || "$VERSION_ID" != "24.04" ]]; then
    echo "ERROR: Ubuntu 24.04 is required."
    exit 1
fi

echo "[OK] Ubuntu 24.04 detected."

# 02. Check ROS 2 Jazzy.

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ERROR: ROS 2 Jazzy is not installed."
    exit 1
fi

source /opt/ros/jazzy/setup.bash

echo "[OK] ROS 2 Jazzy detected."

# 03. Install dependencies.

echo "Installing required dependencies..."

sudo apt update

sudo apt install -y \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    python3-tk \
    ros-jazzy-ros-gz \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    gnome-terminal \
    zenity \
    xdg-utils

# 04. Initialize rosdep.

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init
fi

rosdep update

# 05. Resolve package dependencies.

rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro jazzy \
    -r -y

# 06. Verify Python dependencies.

/usr/bin/python3 - <<'PY'
import numpy
import scipy
import matplotlib
import tkinter

print("NumPy:", numpy.__version__)
print("SciPy:", scipy.__version__)
print("Matplotlib:", matplotlib.__version__)
print("Python dependencies verified.")
PY

# 07. Build workspace.

echo "Building PSO workspace..."

colcon build \
    --symlink-install \
    --base-paths src

source "$ROOT/install/setup.bash"

# 08. Verify ROS executables.

EXECUTABLES="$(ros2 pkg executables robopath_pso)"

echo "$EXECUTABLES"

grep -qx 'robopath_pso pso_planner' <<< "$EXECUTABLES"
grep -qx 'robopath_pso pso_path_follower' <<< "$EXECUTABLES"

# 09. Prepare directories.

mkdir -p "$ROOT/maps"
mkdir -p "$ROOT/results"
mkdir -p "$HOME/.local/share/robopath/pso_results"

# 10. Prepare scripts.

chmod +x "$ROOT/install.sh"

if [[ -f "$ROOT/scripts/run_pso_demo.sh" ]]; then
    chmod +x "$ROOT/scripts/run_pso_demo.sh"
fi

echo
echo "=========================================="
echo " PSO V1.0 installation completed!"
echo "=========================================="
echo
echo "To launch the simulation:"
echo "bash \"$ROOT/scripts/run_pso_demo.sh\""
