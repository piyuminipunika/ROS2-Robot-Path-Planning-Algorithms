# RoboPath Lab – Troubleshooting Guide

**Algorithm:** Enhanced Artificial Potential Field (APF V4.2)  
**Distribution Version:** V1.0  
**Operating System:** Ubuntu 24.04 LTS  
**ROS Version:** ROS 2 Jazzy  
**Simulator:** Gazebo Harmonic

---

## 1. Introduction

This guide helps students, researchers, and developers identify and resolve common problems encountered while installing and running the RoboPath APF simulation.

The guide covers installation, ROS 2 communication, Gazebo simulation, robot navigation, interactive goal selection, performance analysis, and website integration.

---

## 2. ROS 2 Command Not Found

### Problem

```text
ros2: command not found
```

### Possible causes

- ROS 2 Jazzy is not installed.
- The ROS 2 environment has not been sourced.

### Solution

```bash
source /opt/ros/jazzy/setup.bash
```

Verify the installation:

```bash
which ros2
echo $ROS_DISTRO
```

The expected ROS distribution is `jazzy`.

---

## 3. Missing Dependencies

### Problem

The installation or simulation fails because required software packages are missing.

### Solution

Open a terminal inside the APF distribution directory.

```bash
source /opt/ros/jazzy/setup.bash

rosdep update

rosdep install --from-paths src \
--ignore-src --rosdistro jazzy -y
```

Verify the dependencies:

```bash
rosdep check --from-paths src \
--ignore-src --rosdistro jazzy
```

---

## 4. Workspace Build Failure

### Possible causes

- Missing dependencies.
- Incorrect ROS 2 environment.
- Conflicting ROS 2 workspaces.
- Previous build configuration errors.

### Solution

Open a fresh terminal inside the APF distribution directory.

```bash
source /opt/ros/jazzy/setup.bash
echo $AMENT_PREFIX_PATH
```

Check that unrelated workspaces are not sourced.

Build the workspace:

```bash
colcon build --symlink-install
```

After a successful build:

```bash
source install/setup.bash
```

Verify both packages:

```bash
ros2 pkg prefix diff_drive_description
ros2 pkg prefix diff_drive_control
```

Both package paths should refer to the current distribution workspace.

If the build fails, inspect the terminal error messages and the generated `log/` directory.

---

## 5. Gazebo Simulation Does Not Open

### Possible causes

- Gazebo Harmonic is not installed.
- ROS–Gazebo integration packages are missing.
- A previous simulation is still running.
- The workspace has not been built successfully.

### Solution

Verify Gazebo:

```bash
gz sim --versions
```

Install the ROS–Gazebo integration package if required:

```bash
sudo apt install ros-jazzy-ros-gz
```

Run the simulation manually:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 launch diff_drive_description gazebo.launch.py
```

Inspect the terminal output for errors.

---

## 6. Robot Does Not Move

### Possible causes

- No navigation goal has been submitted.
- The navigation controller is not running.
- LiDAR data is unavailable.
- Ground truth odometry is unavailable.
- Navigation has been cancelled.
- A safety condition has stopped the robot.

### Solution

Open a separate terminal and source ROS 2.

```bash
source /opt/ros/jazzy/setup.bash
ros2 node list
ros2 topic list
```

Verify the following topics:

| Topic | Purpose |
|---|---|
| `/lidar` | LiDAR sensor measurements |
| `/ground_truth/odom` | Robot position and orientation |
| `/cmd_vel` | Robot velocity commands |
| `/apf/status` | Navigation status |

Check whether sensor messages are being received:

```bash
ros2 topic echo /lidar --once \
--qos-reliability best_effort
```

```bash
ros2 topic echo /ground_truth/odom --once \
--qos-reliability best_effort
```

Check the navigation status:

```bash
ros2 topic echo /apf/status --once
```

Press `Ctrl+C` if a command continues waiting without receiving data.

Select a valid navigation goal using the interactive GUI and press **Send Goal**.

---

## 7. Navigation Status Indicators

| Status | Description |
|---|---|
| IDLE | Waiting for a navigation goal |
| NAVIGATING | Robot is attempting to reach the active goal |
| GOAL_REACHED | Robot has successfully reached the goal |
| CANCELLED | Navigation has been cancelled |
| STUCK | Maximum recovery attempts have been exhausted |

---

## 8. Robot Becomes Stuck

Artificial Potential Field navigation can encounter local minima, oscillations, and difficult obstacle configurations.

The enhanced controller includes automatic stuck detection and recovery mechanisms. However, successful navigation is not guaranteed in every environment.

### Recovery procedure

1. Observe the robot's current position.
2. Cancel navigation if it is still active.
3. Select a nearby obstacle-free intermediate goal.
4. Press **Send Goal**.
5. Wait until the intermediate goal is reached.
6. Select the original destination again.

Submitting a new goal resets the recovery state.

The controller stops navigation after exhausting its configured maximum of five recovery attempts.

---

## 9. Robot Position Appears Incorrect

Wheel-based odometry may accumulate errors because of wheel slip and other simulation effects.

RoboPath uses Gazebo ground truth odometry for its APF navigation controller and interactive GUI.

Verify ground truth odometry:

```bash
ros2 topic echo /ground_truth/odom --once
```

Check that the reported position approximately matches the robot's position in Gazebo.

Ground truth odometry is a simulation feature and should not be treated as a real-world localization solution.

---

## 10. Interactive GUI Does Not Open

### Possible causes

- Missing Python dependencies.
- ROS 2 environment has not been sourced.
- Workspace environment has not been sourced.
- A graphical desktop session is unavailable.

### Solution

Install the required Python packages:

```bash
sudo apt install python3-numpy \
python3-matplotlib python3-tk
```

From the APF distribution directory:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

python3 scripts/apf_goal_selector_v4.py
```

Gazebo and the APF controller must already be running for live navigation.

---

## 11. Navigation GUI Displays Stale Data

### Possible causes

- Gazebo has been paused or stopped.
- The APF controller has stopped.
- ROS 2 communication has been interrupted.
- Required sensor messages are unavailable.

### Solution

Verify the active ROS 2 nodes and topics:

```bash
ros2 node list
ros2 topic list
```

Check the sensor publishing frequencies:

```bash
ros2 topic hz /lidar
```

```bash
ros2 topic hz /ground_truth/odom
```

Stop each diagnostic command using `Ctrl+C`.

If communication cannot be restored, stop and restart the simulation.

---

## 12. Performance Graphs Are Missing

Performance graphs are automatically generated when a navigation goal is successfully completed.

The default results directory is:

```text
~/.local/share/robopath/apf_results/
```

View the generated files:

```bash
ls -lh ~/.local/share/robopath/apf_results/
```

Open the results directory:

```bash
xdg-open ~/.local/share/robopath/apf_results/
```

A cancelled or unsuccessful navigation attempt does not normally generate a goal-completion graph.

---

## 13. Website Simulation Button Does Not Work

RoboPath Lab uses a local protocol handler to launch the installed ROS 2 simulation from the website.

The website cannot directly execute ROS 2 commands on a user's computer without the local launcher.

### Solution

From the APF distribution directory:

```bash
bash local_launcher/install_launcher.sh
```

Verify protocol registration:

```bash
xdg-mime query default x-scheme-handler/robopath
```

Expected output:

```text
robopath-launcher.desktop
```

Test the launcher:

```bash
xdg-open "robopath://launch/apf"
```

If the browser displays an external application confirmation dialog, approve it only if you intend to launch the simulation.

---

## 14. Simulation Is Already Running

The local launcher checks whether an APF controller is already active to reduce duplicate simulation instances.

Verify active nodes:

```bash
ros2 node list
```

If `/apf_controller` is already running, stop the existing simulation before launching another instance.

---

## 15. Safely Stop the Simulation

Follow this sequence:

1. Press **Cancel Goal** in the interactive GUI if navigation is active.
2. Close the interactive GUI.
3. Open the APF controller terminal and press `Ctrl+C`.
4. Open the Gazebo simulation terminal and press `Ctrl+C`.
5. Close the remaining simulation terminals.

Verify that the simulation nodes have stopped:

```bash
ros2 node list
```

Closing the interactive GUI alone does not stop Gazebo or the APF controller.

---

## 16. Reinstall the Local Launcher

From the APF distribution directory:

```bash
bash local_launcher/uninstall_launcher.sh
```

Then reinstall:

```bash
bash local_launcher/install_launcher.sh
```

Test the protocol:

```bash
xdg-open "robopath://launch/apf"
```

The uninstaller preserves the simulation source files, ROS 2 installation, and generated performance graphs.

It does not automatically restore a previously registered launcher configuration.

---

## 17. Launch the Simulation Without the Website

The simulation can also be launched directly from a terminal.

From the APF distribution directory:

```bash
bash scripts/run_apf_demo_v4.sh
```

This method is useful when diagnosing browser or protocol-handler problems.

---

## 18. Reporting a Problem

When reporting an issue, include:

- Ubuntu version.
- ROS 2 distribution.
- Gazebo version.
- RoboPath distribution version.
- Terminal error messages.
- Navigation status.
- Active ROS 2 topics.
- Steps required to reproduce the problem.
- Screenshots or performance graphs, if available.

Avoid including passwords, access tokens, or other sensitive information.

---

## 19. Testing Status

The portable APF simulation, interactive GUI, performance graph generation, and website launcher have been tested in the development environment.

Installation on additional computers and different hardware configurations requires further validation.

The troubleshooting procedures cover both previously encountered development problems and potential installation or runtime problems.

---

## 20. Conclusion

RoboPath Lab is an educational robotics platform designed to demonstrate autonomous robot navigation and path-planning algorithms.

The enhanced APF controller improves obstacle avoidance and recovery behaviour, but it does not guarantee successful navigation in every environment.

This troubleshooting guide will be updated as additional algorithms, simulation environments, and navigation features are introduced.
