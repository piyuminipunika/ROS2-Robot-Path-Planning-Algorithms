# RoboPath Lab — Particle Swarm Optimization (PSO)

## Autonomous Robot Path Planning with ROS 2 and Gazebo

**Version:** 1.0.0
**Platform:** Ubuntu 24.04 LTS
**ROS Distribution:** ROS 2 Jazzy
**Simulator:** Gazebo Harmonic
**Language:** Python 3
**Release Status:** Educational Pre-release

## 1. Overview

This project implements Particle Swarm Optimization (PSO)
for autonomous mobile robot path planning in a simulated
environment.

The system combines a custom PSO optimization engine,
occupancy-grid collision checking, waypoint tracking,
LiDAR-based safety monitoring, and an interactive
navigation interface.

The PSO planner is implemented independently without
using the Nav2 global planning framework or an A*
fallback planner.

## 2. Main Features

- Custom Particle Swarm Optimization algorithm
- Continuous-coordinate path optimization
- Occupancy-grid environment representation
- Inflated obstacle boundaries
- Segment-based collision checking
- Multi-objective path fitness function
- Autonomous differential-drive robot navigation
- LiDAR-based obstacle stopping
- Live robot position and heading visualization
- Planned path and actual trajectory visualization
- Interactive goal selection
- Navigation cancellation
- PSO optimization performance dashboard
- Robot navigation performance dashboard
- CSV, JSON and PNG results export
- Automatic dependency installer
- One-command simulation launcher
- RoboPath Universal Launcher integration

## 3. System Architecture

```text
User Goal
    |
    v
PSO Global Planner
    |
    v
Optimized Waypoints
    |
    v
PSO Path Follower
    |
    v
Velocity Commands
    |
    v
Gazebo Differential-Drive Robot
    |
    +-- Ground Truth Odometry
    +-- LiDAR Sensor
    |
    v
Live Navigation GUI
```

## 4. PSO Configuration

| Parameter | Value |
|---|---|
| Swarm size | 50 particles |
| Maximum iterations | 150 |
| Intermediate waypoints | 5 |
| Total path points | 7 |
| Particle dimensions | 10 |
| Initial inertia weight | 0.9 |
| Final inertia weight | 0.4 |
| Cognitive coefficient | 1.5 |
| Social coefficient | 1.5 |
| Maximum particle velocity | 0.5 |
| Random seed | 42 |
| Map resolution | 0.10 m |
| Obstacle inflation radius | 0.25 m |

A standard complete optimization run performs 7,550
fitness evaluations, including the initial swarm evaluation.

## 5. Fitness Function

The optimization objective combines:

- Total path length
- Obstacle collision penalties
- Path smoothness penalties
- Obstacle clearance penalties

The planner maintains the best feasible solution separately
and validates the selected path before publishing it.

PSO is a stochastic optimization algorithm and does not
guarantee a globally optimal solution.

## 6. Robot Controller

| Parameter | Value |
|---|---|
| Maximum linear velocity | 0.15 m/s |
| Maximum angular velocity | 0.5 rad/s |
| Linear proportional gain | 0.8 |
| Angular proportional gain | 1.5 |
| Intermediate waypoint tolerance | 0.03 m |
| Final goal tolerance | 0.05 m |
| Obstacle stop distance | 0.30 m |
| Obstacle resume distance | 0.40 m |
| Controller frequency | 10 Hz |
| Sensor timeout | 1.0 s |

The controller uses proportional heading and velocity
control to follow the optimized waypoints.

## 7. System Requirements

- Ubuntu 24.04 LTS
- ROS 2 Jazzy installed
- Desktop graphical environment
- Internet connection during installation
- Administrator access for dependency installation

The installer installs the required Gazebo integration,
Python libraries and ROS dependencies.

## 8. Installation

Open a terminal inside the extracted PSO_V1 directory.

```bash
bash install.sh
```

After installation, verify the ROS executables:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 pkg executables robopath_pso
```

Expected executables:

```text
robopath_pso pso_planner
robopath_pso pso_path_follower
```

## 9. Launch the Simulation

```bash
bash scripts/run_pso_demo.sh
```

The launcher starts:

1. Gazebo simulation
2. ROS-Gazebo bridge
3. PSO planner
4. PSO path follower
5. Live navigation GUI

Run only one RoboPath simulation at a time.

## 10. Website Launcher Integration

Register the local RoboPath protocol handler:

```bash
bash local_launcher/install_launcher.sh
```

Test the registration:

```bash
xdg-open "robopath://launch/pso"
```

The RoboPath Lab website can then request the local
simulation through the registered protocol handler.

The browser may request permission to open the application.

The website does not install ROS or execute shell commands
directly.

To remove the PSO launcher registration:

```bash
bash local_launcher/uninstall_launcher.sh
```

This preserves simulation files, experimental results,
and other registered algorithms.

## 11. Using the Navigation GUI

1. Select a valid goal on the occupancy map.
2. Press Send Goal.
3. Wait for PSO optimization to finish.
4. Observe the optimized path and robot trajectory.
5. Wait for GOAL_REACHED.
6. Press Show Graphs to view performance dashboards.
7. Press Save Results to export the experiment.

### Map Legend

| Colour | Meaning |
|---|---|
| Black | Physical obstacles |
| Grey | Inflated obstacle regions |
| Green | Robot position and heading |
| Red | Selected goal |
| Orange | Optimized PSO path |
| Blue | Intermediate waypoints |
| Purple | Actual robot trajectory |

## 12. Performance Dashboards

### Optimization Performance

- Fitness convergence
- Feasible swarm size
- Inertia weight schedule
- Fitness improvement
- Fitness evaluation count
- Swarm feasibility percentage

### Navigation Performance

- Distance to goal
- Linear velocity
- Angular velocity
- Travelled distance
- Planned and actual trajectory
- Path tracking error

## 13. Results Export

Experiment results are stored in:

```text
~/.local/share/robopath/pso_results/
```

Each experiment directory contains:

```text
navigation_map.png
navigation_performance.png
optimization_performance.png
navigation_data.csv
convergence_data.csv
optimized_path.csv
actual_trajectory.csv
metrics.json
```

Planning and navigation durations are measured using
wall-clock time.

## 14. Example Experimental Results

The following results were recorded during one successful
development experiment.

| Metric | Result |
|---|---|
| Initial fitness | 9.378006 |
| Final fitness | 3.400241 |
| Fitness improvement | 63.74% |
| Final feasible particles | 49/50 |
| Final swarm feasibility | 98% |
| Fitness evaluations | 7,550 |
| Planned path length | 3.4002 m |
| Travelled distance | 3.3443 m |
| Planning time | 24.800 s |
| Navigation time | 35.957 s |
| Final goal error | 4.553 cm |
| Mean tracking error | 0.652 mm |
| Maximum tracking error | 6.687 mm |
| Navigation samples | 706 |

These are results from a single simulated experiment,
not guaranteed performance figures or a statistical benchmark.

## 15. ROS 2 Topics

| Topic | Message Type |
|---|---|
| /pso/goal | geometry_msgs/msg/PoseStamped |
| /pso/path | nav_msgs/msg/Path |
| /pso/status | std_msgs/msg/String |
| /pso/metrics | std_msgs/msg/String |
| /pso/convergence | std_msgs/msg/String |
| /pso/navigation_status | std_msgs/msg/String |
| /pso/cancel | std_msgs/msg/Bool |
| /ground_truth/odom | nav_msgs/msg/Odometry |
| /lidar | sensor_msgs/msg/LaserScan |
| /cmd_vel | geometry_msgs/msg/Twist |

## 16. Standalone Algorithm Testing

Source the installed workspace:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Run the algorithm tests:

```bash
python3 scripts/test_particle.py
python3 scripts/test_collision_checker.py
python3 scripts/test_fitness_function.py
python3 scripts/test_pso.py
```

Launch the standalone PSO visualizer:

```bash
python3 scripts/pso_visualizer.py
```

## 17. Stopping the Simulation

Cancel active navigation before closing the GUI.

Close the GUI and stop the planner, path follower and
Gazebo processes using Ctrl+C in their respective terminals.

Closing the GUI alone does not terminate the complete
simulation.

## 18. Known Limitations

- The environment uses a predefined static occupancy grid.
- Localization uses simulated ground-truth odometry.
- SLAM is not implemented.
- Dynamic obstacle replanning is not implemented.
- PSO does not guarantee global optimality.
- Optimization time depends on available CPU resources.
- LiDAR safety monitoring is limited to the front sector.
- Cancellation during optimization discards the result
  but does not immediately terminate the computation.
- Performance measurements are simulation-based.
- Fresh-machine installation requires further validation.
- Emergency stopping and cancellation during movement
  require additional testing.

This project is intended for robotics education,
simulation and experimental algorithm analysis.

It is not a safety-certified physical robot controller.

## 19. Troubleshooting

See TROUBLESHOOTING.md for installation, launch,
navigation and results-export troubleshooting.

## 20. Project

Part of the RoboPath Lab — Robot Path Planning Algorithms
educational project.
