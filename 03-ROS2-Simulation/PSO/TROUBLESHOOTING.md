# RoboPath Lab — PSO Troubleshooting Guide

## 1. ROS 2 Jazzy Not Found

Verify the installation:

```bash
ls /opt/ros/jazzy/setup.bash
```

Install ROS 2 Jazzy before running the PSO installer.

## 2. Workspace Build Failure

From the PSO_V1 directory:

```bash
source /opt/ros/jazzy/setup.bash

rosdep update

rosdep install --from-paths src \
  --ignore-src --rosdistro jazzy -r -y

colcon build --symlink-install --base-paths src
```

Inspect the first build error before attempting further changes.

## 3. No Executable Found

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 pkg executables robopath_pso
```

If the executables are missing, rebuild the workspace.

## 4. Gazebo Does Not Start

Verify Gazebo integration:

```bash
ros2 pkg prefix ros_gz_sim
```

Install missing dependencies using install.sh.

Inspect the Gazebo terminal for error messages.

## 5. Another Simulation Is Running

```bash
ros2 node list
```

Close previous APF, A*, PSO or other robot simulation
processes before starting a new simulation.

Do not run multiple controllers publishing to /cmd_vel.

## 6. Robot Does Not Move

Check the planner:

```bash
ros2 topic echo /pso/status --once
```

Check the navigation controller:

```bash
ros2 topic echo /pso/navigation_status --once
```

Check the velocity command publishers:

```bash
ros2 topic info /cmd_vel --verbose
```

## 7. Sensor Timeout

Check ground-truth odometry:

```bash
ros2 topic hz /ground_truth/odom
```

Check LiDAR messages:

```bash
ros2 topic hz /lidar
```

Verify that Gazebo is running and not paused.

## 8. Invalid Goal

Select a goal inside a free region of the occupancy map.

Avoid black obstacle regions and grey inflated boundaries.

## 9. Optimization Takes Too Long

PSO performs thousands of fitness evaluations during
a standard optimization run.

Planning time depends on CPU performance and concurrent
simulation workloads.

Wait for PATH_FOUND or a planner failure status.

## 10. Obstacle Stop

The robot stops when a nearby obstacle is detected in
the monitored LiDAR sector.

If the obstacle remains, cancel navigation and select
another valid goal.

Dynamic obstacle replanning is not implemented.

## 11. Cancel Navigation

Use the GUI Cancel button or publish:

```bash
ros2 topic pub --once /pso/cancel \
  std_msgs/msg/Bool "{data: true}"
```

If necessary, pause Gazebo.

## 12. Website Launch Button Does Not Work

Verify the protocol handler:

```bash
xdg-mime query default x-scheme-handler/robopath
```

Expected result:

```text
robopath-launcher.desktop
```

Register the launcher again:

```bash
bash local_launcher/install_launcher.sh
```

Test it directly:

```bash
xdg-open "robopath://launch/pso"
```

## 13. Manual Launch Alternative

If browser integration is unavailable:

```bash
bash scripts/run_pso_demo.sh
```

## 14. Performance Graphs Do Not Appear

Complete an optimization and navigation experiment
before pressing Show Graphs.

Inspect the GUI terminal for Python errors.

## 15. Results Are Not Saved

Complete a valid navigation experiment before pressing
Save Results.

Check the results directory:

```bash
ls -lh ~/.local/share/robopath/pso_results/
```

If export fails, inspect the GUI terminal.

An incomplete experiment directory may remain after
an export error.

## 16. GUI Closed but Simulation Is Still Running

Closing the GUI does not automatically terminate
Gazebo, the planner or the path follower.

Stop the remaining processes using Ctrl+C in their
respective terminals.

## 17. Older Launcher Installer Overwrites V2

Older APF or A* launcher installers may overwrite
the shared Universal Launcher with an earlier version.

Run the PSO launcher installer again to restore V2.

If an algorithm registration is missing, register that
algorithm again and then reinstall the PSO launcher.
