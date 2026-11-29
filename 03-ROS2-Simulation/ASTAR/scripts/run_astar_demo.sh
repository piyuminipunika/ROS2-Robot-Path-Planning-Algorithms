#!/usr/bin/env bash

set -e

export ROBOPATH_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=========================================="
echo "       ROBOPATH LAB - A* V1.0"
echo "       ROS 2 Jazzy + Gazebo Harmonic"
echo "=========================================="

# Check ROS installation

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ERROR: ROS 2 Jazzy is not installed."
    exit 1
fi

# Check workspace installation

if [[ ! -f "$ROBOPATH_ROOT/install/setup.bash" ]]; then
    echo "ERROR: A* workspace is not built."
    echo "Please run install.sh first."
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

# Prevent duplicate simulation sessions

existing_nodes="$(ros2 node list)"

if grep -Eq '^/(astar_planner|path_follower|apf_controller|ros_gz_bridge|robot_state_publisher)$' \
    <<< "$existing_nodes"
then
    echo "ERROR: Another simulation or controller is running."
    echo "Close the existing simulation before launching A*."
    exit 1
fi

# Wait for actual ROS topic data

wait_for_topic()
{
    local topic="$1"

    for ((i=1; i<=20; i++))
    do
        if timeout 5s ros2 topic echo "$topic" \
            --once \
            --qos-reliability best_effort \
            > /dev/null 2>&1
        then
            return 0
        fi

        sleep 1
    done

    echo "ERROR: No data received from $topic"
    return 1
}

# Terminal 01 - Gazebo

echo "[1/4] Launching Gazebo..."

gnome-terminal --title="01 - A* Gazebo Simulation" -- bash -c '
source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

ros2 launch diff_drive_description gazebo.launch.py

exec bash
'

echo "Waiting for LiDAR..."

wait_for_topic /lidar

echo "LiDAR ready!"

echo "Waiting for ground truth odometry..."

wait_for_topic /ground_truth/odom

echo "Odometry ready!"

# Terminal 02 - A* Planner

echo "[2/4] Launching A* Planner..."

gnome-terminal --title="02 - A* Planner" -- bash -c '
source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

ros2 run robopath_astar astar_planner

exec bash
'

echo "Waiting for planner..."

wait_for_topic /astar/status

echo "A* Planner ready!"

# Terminal 03 - Path Follower

echo "[3/4] Launching Path Follower..."

gnome-terminal --title="03 - A* Path Follower" -- bash -c '
source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

ros2 run robopath_astar path_follower

exec bash
'

echo "Waiting for navigation controller..."

wait_for_topic /astar/navigation_status

echo "Path Follower ready!"

# Terminal 04 - Interactive GUI

echo "[4/4] Opening Live Navigation GUI..."

echo "=========================================="
echo "            SYSTEM READY"
echo "=========================================="

echo "Select a free cell and press Send Goal."
echo "Use Cancel to stop navigation."

python3 "$ROBOPATH_ROOT/scripts/astar_live_gui.py"

echo ""
echo "Navigation GUI closed."
echo "Gazebo, planner and path follower remain running."
echo "Stop their terminals when finished."
