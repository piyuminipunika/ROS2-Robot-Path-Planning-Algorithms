#!/bin/bash

set -e

export ROBOPATH_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

clear

echo "=========================================="
echo "       ROBOPATH APF V4.2 - PORTABLE"
echo "       ROS 2 Jazzy + Gazebo Harmonic"
echo "=========================================="

# Wait for ROS topic data

wait_for_topic()
{
    local topic="$1"

    for ((i=1; i<=20; i++))
    do
        if timeout 5s ros2 topic echo "$topic" \
            --once --qos-reliability best_effort \
            > /dev/null 2>&1
        then
            return 0
        fi

        sleep 1
    done

    echo "ERROR: No data from $topic"
    return 1
}

# Terminal 01 - Gazebo

echo "Launching Gazebo..."

gnome-terminal --title="01 - Gazebo Simulation" -- bash -c '
source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

ros2 launch diff_drive_description gazebo.launch.py

exec bash
'

# Wait for sensors

echo "Waiting for LiDAR..."
wait_for_topic /lidar
echo "LiDAR ready!"

echo "Waiting for Odometry..."
wait_for_topic /ground_truth/odom
echo "Odometry ready!"

# Terminal 02 - APF Controller

echo "Launching APF Controller..."

gnome-terminal --title="02 - APF Controller V4" -- bash -c '
source /opt/ros/jazzy/setup.bash
source "$ROBOPATH_ROOT/install/setup.bash"

ros2 launch diff_drive_control apf.launch.py

exec bash
'

# Wait for controller

echo "Waiting for APF Controller..."

wait_for_topic /apf/status

echo "APF Controller ready!"

echo "=========================================="
echo "       SYSTEM READY"
echo "=========================================="
echo ""
echo "Robot is waiting for a goal."
echo ""
echo "Send a goal:"
echo 'ros2 param set /apf_controller goal "[4.0, -1.0]"'
echo ""
echo "Cancel navigation:"
echo 'ros2 param set /apf_controller cancel_navigation true'
echo ""


# Launch interactive navigation GUI

echo "Opening Interactive Navigation Map..."

python3 "$ROBOPATH_ROOT/scripts/apf_goal_selector_v4.py"

echo "Interactive map closed."
echo "Gazebo and APF controller remain running."
