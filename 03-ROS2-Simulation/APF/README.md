# RoboPath Lab — Enhanced Artificial Potential Field (APF)

![ROS 2](https://img.shields.io/badge/ROS2-Jazzy-blue)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-orange)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-green)
![Python](https://img.shields.io/badge/Python-3-blue)
![Version](https://img.shields.io/badge/Version-1.0-brightgreen)

## 1. Project Overview

RoboPath Lab is an educational robotics platform designed to demonstrate, implement, visualize, and evaluate robot path planning algorithms.

This module provides a ROS 2 and Gazebo implementation of an Enhanced Artificial Potential Field (APF) algorithm for autonomous mobile robot navigation.

The simulation allows users to select navigation goals interactively, observe obstacle avoidance, monitor robot movement, and analyze navigation performance.

## 2. Version Information

| Component | Version |
|---|---|
| Distribution Package | V1.0 |
| APF Controller | V4.2 |
| RoboPath Lab Website | V3.0 |
| ROS 2 | Jazzy Jalisco |
| Gazebo | Harmonic |
| Operating System | Ubuntu 24.04 LTS |

## 3. Key Features

- Autonomous goal-based navigation
- LiDAR-based obstacle detection
- Artificial Potential Field navigation
- Attractive and repulsive force calculation
- Automatic stuck detection
- Recovery mechanism
- Force smoothing
- Turning hysteresis
- Velocity control
- Interactive goal selection
- Real-time robot position visualization
- Robot trajectory visualization
- Multiple sequential navigation goals
- Navigation cancellation
- Automatic performance graph generation
- Portable workspace configuration
- Website-to-Gazebo integration
- Local launcher installation and removal

## 4. System Architecture

```text
RoboPath Lab Website
         |
         v
Local Simulation Launcher
         |
         v
ROS 2 Launch System
         |
         +----------------------+
         |                      |
         v                      v
Gazebo Simulation       Interactive GUI
         |                      |
         |                 Navigation Goal
         |                      |
         v                      v
LiDAR + Odometry ------> APF Controller
         ^                      |
         |                      v
         +--------------- Robot Motion
```

## 5. System Requirements

- Ubuntu 24.04 LTS
- ROS 2 Jazzy Jalisco
- Gazebo Harmonic
- Python 3
- ROS 2 Python libraries
- NumPy
- Matplotlib
- Tkinter
- Colcon
- Rosdep
- GNOME Terminal
- Internet connection for dependency installation

## 6. Installation

Once the distribution package has been made available, open a terminal inside the APF package directory.

Run the automatic installer:

```bash
bash install.sh
```

The installer checks the operating system, verifies the ROS 2 installation, installs required dependencies, builds the workspace, and prepares the simulation.

ROS 2 Jazzy must already be installed.

## 7. Running the Simulation

### Method 1 — Terminal

From the APF package directory:

```bash
bash scripts/run_apf_demo_v4.sh
```

This launches the Gazebo simulation, APF controller, and interactive navigation interface.

### Method 2 — RoboPath Lab Website

Install the local launcher:

```bash
bash local_launcher/install_launcher.sh
```

Test the launcher:

```bash
xdg-open "robopath://launch/apf"
```

Visit the RoboPath Lab website:

https://piyuminipunika.github.io/ROS2-Robot-Path-Planning-Algorithms/

Select the APF algorithm and click **Launch Gazebo Simulation**.

The website launches the locally installed simulation through a custom URL protocol. It does not run Gazebo directly inside the browser.

## 8. Interactive Navigation

1. Start the simulation.
2. Select a valid navigation goal on the interactive map.
3. Click **Send Goal**.
4. Observe the robot navigating toward the selected goal.
5. Monitor the robot position, trajectory, and navigation status.
6. Select another goal after navigation is complete.
7. Use **Cancel Goal** to stop active navigation.

## 9. Navigation Status

| Status | Description |
|---|---|
| IDLE | Waiting for a navigation goal |
| NAVIGATING | Navigation is active |
| GOAL_REACHED | Robot has reached the goal |
| CANCELLED | Navigation has been cancelled |
| STUCK | Recovery attempts have been exhausted |

If the robot enters the STUCK state, select a nearby obstacle-free intermediate goal and retry navigation.

## 10. Performance Analysis

Performance graphs are generated automatically after successful goal completion.

Results are stored in:

```text
~/.local/share/robopath/apf_results/
```

The generated graphs show the distance to the navigation goal over successive control samples.

To access the results directory:

```bash
xdg-open ~/.local/share/robopath/apf_results/
```

## 11. ROS 2 Communication

| Topic | Message Type | Purpose |
|---|---|---|
| `/lidar` | sensor_msgs/msg/LaserScan | Obstacle detection |
| `/ground_truth/odom` | nav_msgs/msg/Odometry | Simulated robot localization |
| `/cmd_vel` | geometry_msgs/msg/Twist | Robot velocity commands |
| `/apf/status` | std_msgs/msg/String | Navigation status |

## 12. Project Structure

```text
APF_V1/
├── README.md
├── ATTRIBUTION.md
├── TROUBLESHOOTING.md
├── .gitignore
├── install.sh
├── local_launcher/
│   ├── launcher.py
│   ├── install_launcher.sh
│   └── uninstall_launcher.sh
├── scripts/
│   ├── run_apf_demo_v4.sh
│   ├── apf_goal_selector_v4.py
│   └── apf_monitor.py
└── src/
    ├── diff_drive_control/
    └── diff_drive_description/
```

## 13. Uninstalling the Local Launcher

To remove the portable launcher registration:

```bash
bash local_launcher/uninstall_launcher.sh
```

This removes the associated desktop launcher configuration without deleting ROS 2, Gazebo, simulation source files, or performance graphs.

Previous launcher configurations are not automatically restored.

## 14. Known Limitations

- APF navigation may encounter local minima.
- Automatic recovery does not guarantee successful navigation.
- The shortest path is not guaranteed.
- The controller does not perform global path planning.
- Localization currently uses Gazebo ground truth odometry.
- Clean installation on a separate computer remains to be validated.

Detailed algorithm limitations and experimental failure scenarios will be documented separately.

## 15. Future Development

- A* path planning
- Particle Swarm Optimization (PSO)
- Hybrid path planning algorithms
- Algorithm performance comparison
- Advanced navigation visualization
- Real-world robot implementation

## 16. Attribution and Licensing

This implementation builds upon existing robotics reference material and includes additional navigation, visualization, recovery, and integration features.

See `ATTRIBUTION.md` for reference information.

Public redistribution of third-party source code is pending confirmation of the applicable permissions.

## 17. Project Status

- APF simulation: Implemented
- Portable workspace: Tested locally
- Interactive navigation: Tested locally
- Website integration: Tested locally
- Launcher installation and removal: Tested locally
- Independent computer installation: Pending
- Public distribution: Pending

---

**RoboPath Lab — Robot Path Planning Learning Platform**
