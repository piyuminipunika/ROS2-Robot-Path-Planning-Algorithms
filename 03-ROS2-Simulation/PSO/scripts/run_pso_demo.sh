#!/usr/bin/env bash

set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

cd "$ROOT"

echo "=========================================="
echo " RoboPath Lab - PSO Autonomous Navigation"
echo "=========================================="

# 01. Verify installation.

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "ERROR: ROS 2 Jazzy not installed."
    exit 1
fi

if [[ ! -f "$ROOT/install/setup.bash" ]]; then
    echo "ERROR: PSO workspace is not built."
    echo "Run: bash install.sh"
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"

# 02. Prevent conflicting simulations.

if ! NODES="$(timeout 10s ros2 node list)"; then
    echo "ERROR: Unable to check running ROS nodes."
    exit 1
fi

if echo "$NODES" | grep -Eq \
'^/(pso_planner|pso_path_follower|astar_planner|path_follower|apf_controller|robot_state_publisher|ros_gz_bridge)$'; then

    echo "ERROR: Another RoboPath simulation may be running."
    echo "Close existing simulation terminals first."
    exit 1
fi

# 03. Helper function for opening ROS terminals.

open_ros_terminal() {

    local title="$1"
    shift

    gnome-terminal \
        --title="$title" \
        -- bash -c '
            source /opt/ros/jazzy/setup.bash
            source "$1/install/setup.bash"
            cd "$1"
            shift
            "$@"
            result=$?
            echo "Process exited with status: $result"
            exec bash
        ' bash "$ROOT" "$@"
}

# 04. Wait for actual ROS topic messages.

wait_for_topic() {

    local topic="$1"

    echo "Waiting for $topic ..."

    for attempt in $(seq 1 20); do

        if timeout 5s ros2 topic echo \
            "$topic" \
            --once \
            --qos-reliability best_effort \
            >/dev/null 2>&1; then

            echo "[OK] $topic is active."
            return 0

        fi

        sleep 1

    done

    echo "ERROR: No messages received from $topic."
    echo "Check the simulation terminals."
    return 1
}

# 05. Start Gazebo.

echo "Starting Gazebo simulation..."

open_ros_terminal \
    "RoboPath PSO - Gazebo" \
    ros2 launch diff_drive_description gazebo.launch.py

wait_for_topic /ground_truth/odom
wait_for_topic /lidar

# 06. Start PSO planner.

echo "Starting PSO planner..."

open_ros_terminal \
    "RoboPath PSO - Planner" \
    ros2 run robopath_pso pso_planner

wait_for_topic /pso/status

# 07. Start path follower.

echo "Starting PSO path follower..."

open_ros_terminal \
    "RoboPath PSO - Path Follower" \
    ros2 run robopath_pso pso_path_follower

wait_for_topic /pso/navigation_status

# 08. Start live GUI.

echo "Launching PSO Live Navigation GUI..."

/usr/bin/python3 "$ROOT/scripts/pso_live_gui.py"

echo
echo "PSO GUI closed."
echo "Close the planner, follower and Gazebo terminals"
echo "to stop the remaining simulation processes."
