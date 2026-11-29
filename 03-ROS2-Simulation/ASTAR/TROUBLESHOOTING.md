# RoboPath A* V1.0 — Troubleshooting Guide

## 1. ROS 2 Jazzy Not Found

Check whether ROS 2 Jazzy is installed:

```bash
ls /opt/ros/jazzy/
```

Source the ROS environment:

```bash
source /opt/ros/jazzy/setup.bash
```

## 2. Workspace Is Not Built

Open a terminal inside the A* distribution directory and run:

```bash
./install.sh
```

Verify the installed package:

```bash
source install/setup.bash
ros2 pkg prefix robopath_astar
```

## 3. Permission Denied

Make the required scripts executable:

```bash
chmod +x install.sh
chmod +x scripts/run_astar_demo.sh
chmod +x local_launcher/*.sh
```

## 4. Another Simulation Is Already Running

Check active ROS 2 nodes:

```bash
ros2 node list
```

Stop existing Gazebo simulations and navigation controllers using Ctrl+C in their respective terminals.

Do not run APF and A* simulations simultaneously in the same ROS environment.

## 5. LiDAR Data Not Received

Check available topics:

```bash
ros2 topic list
```

Check LiDAR data frequency:

```bash
ros2 topic hz /lidar
```

Check whether Gazebo is running and whether the simulation is paused.

## 6. Odometry Data Not Received

```bash
ros2 topic echo /ground_truth/odom --once
```

Verify that the Gazebo odometry publisher and ROS-Gazebo bridge are running.

## 7. Robot Does Not Move

Check the navigation controller:

```bash
ros2 topic echo /astar/navigation_status
```

Check velocity commands:

```bash
ros2 topic echo /cmd_vel
```

Possible causes include an occupied goal, unavailable path, missing sensor data, obstacle stopping, or an inactive controller.

## 8. Invalid Goal

Select a free cell outside occupied and inflated obstacle regions.

Avoid selecting goals inside walls or obstacles.

## 9. No Path Found

Select a reachable destination.

The planner cannot generate paths through occupied cells or through gaps blocked by obstacle inflation.

## 10. Website Launch Button Does Not Work

Reinstall the local launcher:

```bash
./local_launcher/install_launcher.sh
```

Verify protocol registration:

```bash
xdg-mime query default x-scheme-handler/robopath
```

Expected result:

```text
robopath-launcher.desktop
```

Test the protocol manually:

```bash
xdg-open "robopath://launch/astar"
```

Allow the browser to open the external application when prompted.

## 11. APF Works but A* Does Not

Check the shared launcher configuration:

```bash
cat ~/.local/share/robopath/launcher/algorithms.json
```

Confirm that the astar entry points to the correct installation directory.

Run the A* launcher installer again if necessary.

Older APF launcher installers may overwrite the Universal Launcher protocol registration. Reinstalling the A* Universal Launcher can restore it.

## 12. Performance Graphs Are Unavailable

Complete or cancel a navigation experiment before opening the performance graphs.

Navigation samples must be available.

## 13. Results Directory Not Found

The results directory may not contain any files until an experiment is saved.

```bash
ls ~/.local/share/robopath/astar_results/
```

Use Save Results after completing a navigation experiment.

## 14. Simulation Continues After Closing the GUI

This is expected behavior.

Stop Gazebo, the planner, and the path follower individually using Ctrl+C.

## 15. Remove A* Launcher Registration

```bash
./local_launcher/uninstall_launcher.sh
```

Other registered algorithms and saved experiment results are preserved.
