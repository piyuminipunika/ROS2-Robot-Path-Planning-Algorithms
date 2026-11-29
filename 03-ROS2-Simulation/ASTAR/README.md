# RoboPath — A* Autonomous Robot Navigation V1.0

![ROS 2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-green)
![Python](https://img.shields.io/badge/Python-3.12-blue)
![Release](https://img.shields.io/badge/Release-V1.0-yellow)

## Overview

RoboPath A* is an autonomous mobile robot navigation simulation developed using ROS 2 Jazzy, Gazebo Harmonic, and Python.

The project implements the A* path planning algorithm from scratch and integrates it with a differential-drive robot, occupancy grid mapping, waypoint tracking, interactive goal selection, and navigation performance analysis.

The system operates without relying on the Nav2 navigation stack.

## Key Features

- Custom A* path planning algorithm
- Eight-connected grid navigation
- Octile distance heuristic
- Automatic occupancy grid generation from the Gazebo world
- Obstacle inflation and diagonal corner-cutting prevention
- Autonomous waypoint tracking
- LiDAR-based obstacle stopping
- Ground-truth odometry feedback
- Interactive navigation GUI
- Sequential multiple-goal navigation
- Real-time robot trajectory visualization
- Navigation performance graphs
- CSV, JSON, and PNG result export
- Automatic installation script
- One-click simulation launcher
- RoboPath Universal Launcher integration

## System Requirements

| Component | Requirement |
|---|---|
| Operating System | Ubuntu 24.04 LTS |
| ROS Distribution | ROS 2 Jazzy |
| Simulator | Gazebo Harmonic |
| Programming Language | Python 3 |
| Visualization | Matplotlib |
| Numerical Computing | NumPy |
| Build System | Colcon |

ROS 2 Jazzy must be installed before running the installer.

## Installation

Extract the downloaded release package and open a terminal inside the extracted directory.

```bash
chmod +x install.sh
./install.sh
```

The installer prepares the required dependencies and builds the ROS 2 workspace.

## Running the Simulation

```bash
./scripts/run_astar_demo.sh
```

The launcher starts Gazebo, waits for sensor data, starts the A* planner and path follower, and opens the interactive navigation GUI.

## Website Launcher Integration

To enable simulation launching directly from RoboPath Lab:

```bash
chmod +x local_launcher/install_launcher.sh
./local_launcher/install_launcher.sh
```

Test the registered protocol:

```bash
xdg-open "robopath://launch/astar"
```

Existing compatible algorithm registrations are preserved.

## How to Use

1. Launch the simulation.
2. Wait until the navigation GUI opens.
3. Select a free cell on the occupancy grid.
4. Click Send Goal.
5. Observe the planned path and actual robot trajectory.
6. Wait until the robot reaches its destination.
7. Click Show Graphs to analyze navigation performance.
8. Click Save Results to export the experiment data.

Use Cancel to stop active navigation.

Reset View clears the visualization without resetting the robot's physical position.

## A* Algorithm

The A* algorithm evaluates candidate nodes using:

```text
f(n) = g(n) + h(n)
```

Where:

- g(n): accumulated movement cost from the start node.
- h(n): estimated remaining cost to the goal.
- f(n): estimated total path cost.

The implementation uses an eight-connected occupancy grid and the Octile distance heuristic.

## Navigation Configuration

| Parameter | Value |
|---|---|
| Grid resolution | 0.10 m |
| Map dimensions | 100 × 100 cells |
| Environment dimensions | 10 × 10 m |
| Obstacle inflation radius | 0.25 m |
| Connectivity | 8-connected |
| Heuristic | Octile distance |
| Robot type | Differential drive |
| Localization feedback | Ground-truth odometry |

## System Architecture

```text
Gazebo World
     |
     v
Occupancy Grid Generation
     |
     v
A* Global Path Planner
     |
     v
Waypoint Path Follower
     |
     v
Velocity Commands
     |
     v
Differential Drive Robot
```

LiDAR measurements and ground-truth odometry provide feedback to the navigation controller.

## Performance Analysis

The interactive GUI provides the following measurements:

- Planning time
- Expanded nodes
- Planned path length
- Actual travelled distance
- Navigation duration
- Goal error
- Path length ratio
- Mean tracking error
- Maximum tracking error
- Linear velocity
- Angular velocity

## Saved Results

Navigation results are stored in:

```text
~/.local/share/robopath/astar_results/
```

Each saved experiment can contain:

```text
run_YYYYMMDD_HHMMSS/
├── navigation_map.png
├── performance_graphs.png
├── navigation_data.csv
└── metrics.json
```

## Algorithm Validation

Run the standalone A* tests:

```bash
python3 scripts/test_astar.py
```

The implementation has passed six test scenarios covering simple navigation, obstacle avoidance during planning, different goal locations, occupied goal rejection, and identical start and goal positions.

## Project Structure

```text
ASTAR_V1/
├── src/
│   ├── diff_drive_description/
│   └── robopath_astar/
├── scripts/
│   ├── astar_live_gui.py
│   ├── run_astar_demo.sh
│   └── test_astar.py
├── local_launcher/
│   ├── launcher.py
│   ├── install_launcher.sh
│   └── uninstall_launcher.sh
├── install.sh
├── README.md
└── TROUBLESHOOTING.md
```

## Stopping the Simulation

Cancel active navigation before closing the GUI.

Closing the GUI does not automatically terminate Gazebo, the A* planner, or the path follower.

Press Ctrl+C in their respective terminals to stop the simulation completely.

## Uninstalling Website Launcher Integration

```bash
./local_launcher/uninstall_launcher.sh
```

This removes the current A* launcher registration while preserving other registered algorithms, simulation files, and saved performance results.

## Current Limitations

- The occupancy grid is generated from a predefined static Gazebo environment rather than SLAM.
- Ground-truth odometry is used instead of real-world localization.
- Dynamic obstacles are not automatically incorporated into the global occupancy grid.
- LiDAR-based stopping does not provide dynamic global replanning.
- A* optimality applies to the defined discrete grid, not necessarily the continuous robot trajectory.
- Fresh-machine installation, results export, and additional safety tests remain pending.

## Release Status

Version: V1.0

Release type: Educational simulation pre-release.

Developed as part of the RoboPath Lab robotics path planning project.
