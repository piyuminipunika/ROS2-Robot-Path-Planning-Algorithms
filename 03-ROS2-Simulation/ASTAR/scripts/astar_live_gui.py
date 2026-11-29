#!/usr/bin/env python3
"""RoboPath Lab - A* Live Navigation GUI."""

import json
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from matplotlib.widgets import Button
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from std_msgs.msg import String, Bool

from ament_index_python.packages import (
    get_package_share_directory
)

from robopath_astar.occupancy_grid import OccupancyGrid


class AStarLiveGUI(Node):

    def __init__(self):

        super().__init__("astar_live_gui")

        world_file = (
            Path(get_package_share_directory(
                "diff_drive_description"
            ))
            / "worlds"
            / "my_world.sdf"
        )

        self.grid = OccupancyGrid(
            world_file,
            resolution=0.1,
            inflation_radius=0.25
        )

        # Robot information

        self.robot = None
        self.yaw = 0.0
        self.last_odom = None

        self.selected_goal = None
        self.active_goal = None

        self.trajectory = []
        self.planned_path = []
        self.expanded_nodes = []

        self.planner_status = "WAITING"
        self.navigation_status = "WAITING"

        self.completed_goals = 0
        self.waypoint_index = 0
        self.total_waypoints = 0

        self.metrics = {}

        self.travelled_distance = 0.0
        self.navigation_start = None
        self.navigation_time = 0.0
        self.tracking = False
        self.initial_completed_goals = 0
        self.navigation_confirmed = False
        self.samples = []

        self.notice = "Click a free cell to select a goal."

        # ROS publishers

        self.goal_pub = self.create_publisher(
            PoseStamped, "/astar/goal", 10
        )

        self.cancel_pub = self.create_publisher(
            Bool, "/astar/cancel", 10
        )

        # ROS subscribers

        self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            PathMsg,
            "/astar/path",
            self.path_callback,
            10
        )

        self.create_subscription(
            PathMsg,
            "/astar/expanded_nodes",
            self.expanded_callback,
            10
        )

        self.create_subscription(
            String,
            "/astar/status",
            self.planner_status_callback,
            10
        )

        self.create_subscription(
            String,
            "/astar/navigation_status",
            self.navigation_status_callback,
            10
        )

        self.create_subscription(
            String,
            "/astar/metrics",
            self.metrics_callback,
            10
        )

        self.create_gui()

    def odom_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        if not all(math.isfinite(v) for v in (
            p.x, p.y, q.x, q.y, q.z, q.w
        )):
            return

        self.robot = (p.x, p.y)
        self.last_odom = time.monotonic()

        self.yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        if self.tracking:

            if not self.trajectory:

                self.trajectory.append(self.robot)

            else:

                px, py = self.trajectory[-1]

                distance = math.hypot(
                    p.x - px,
                    p.y - py
                )

                if distance >= 0.01:

                    self.travelled_distance += distance

                    self.trajectory.append(self.robot)

        if self.tracking and self.active_goal:

            elapsed = time.monotonic() - self.navigation_start

            remaining = math.hypot(
                self.active_goal[0] - p.x,
                self.active_goal[1] - p.y
            )

            linear_velocity = math.hypot(
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y
            )

            angular_velocity = msg.twist.twist.angular.z

            self.samples.append({
                "time_s": elapsed,
                "x_m": p.x,
                "y_m": p.y,
                "distance_to_goal_m": remaining,
                "travelled_distance_m": self.travelled_distance,
                "linear_velocity_mps": linear_velocity,
                "angular_velocity_radps": angular_velocity
            })

    def path_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        self.planned_path = [
            (
                p.pose.position.x,
                p.pose.position.y
            )
            for p in msg.poses
        ]

    def expanded_callback(self, msg):

        self.expanded_nodes = [
            (
                p.pose.position.x,
                p.pose.position.y
            )
            for p in msg.poses
        ]

    def planner_status_callback(self, msg):

        self.planner_status = msg.data

    def navigation_status_callback(self, msg):

        parts = msg.data.split("|")

        if len(parts) != 4:
            return

        try:

            self.navigation_status = parts[0]
            self.completed_goals = int(parts[1])
            self.waypoint_index = int(parts[2])
            self.total_waypoints = int(parts[3])

        except ValueError:
            return

        terminal_states = {
            "GOAL_REACHED",
            "CANCELLED",
            "NO_PATH",
            "INVALID_PATH",
            "BOUNDARY_STOP"
        }

        if self.tracking and self.navigation_status in {
            "ALIGNING",
            "FOLLOWING",
            "OBSTACLE_STOP",
            "SENSOR_TIMEOUT"
        }:
            self.navigation_confirmed = True

        goal_completed = (
            self.navigation_status == "GOAL_REACHED"
            and self.completed_goals > self.initial_completed_goals
        )

        navigation_ended = (
            self.navigation_confirmed
            and self.navigation_status in terminal_states
            and self.navigation_status != "GOAL_REACHED"
        )

        if self.tracking and (
            goal_completed or navigation_ended
        ):

            self.navigation_time = (
                time.monotonic()
                - self.navigation_start
            )

            self.tracking = False

            self.notice = self.navigation_status

    def metrics_callback(self, msg):

        try:
            self.metrics = json.loads(msg.data)

        except json.JSONDecodeError:
            pass

    def create_gui(self):

        self.fig, self.ax = plt.subplots(
            figsize=(13, 8)
        )

        self.fig.canvas.manager.set_window_title(
            "RoboPath Lab - A* Live Navigation"
        )

        self.fig.subplots_adjust(
            left=0.07,
            right=0.70,
            top=0.90,
            bottom=0.19
        )

        self.fig.suptitle(
            "RoboPath Lab | A* Autonomous Navigation",
            fontsize=18,
            fontweight="bold"
        )

        display_map = np.zeros_like(
            self.grid.raw_grid
        )

        display_map[
            self.grid.inflated_grid > 0
        ] = 1

        display_map[
            self.grid.raw_grid > 0
        ] = 2

        cmap = ListedColormap([
            "white",
            "#cbd5e1",
            "#263238"
        ])

        self.ax.imshow(
            display_map,
            origin="lower",
            extent=[
                self.grid.x_min,
                self.grid.x_max,
                self.grid.y_min,
                self.grid.y_max
            ],
            cmap=cmap,
            vmin=0,
            vmax=2,
            interpolation="nearest"
        )

        self.ax.set_aspect("equal")

        self.ax.set_xlim(-5, 5)
        self.ax.set_ylim(-5, 5)

        self.ax.set_xlabel("X position (m)")
        self.ax.set_ylabel("Y position (m)")

        self.ax.set_xticks(range(-5, 6))
        self.ax.set_yticks(range(-5, 6))

        self.ax.grid(alpha=0.15)

        # Expanded A* nodes

        self.expanded_artist = self.ax.scatter(
            [], [],
            s=10,
            color="royalblue",
            alpha=0.30,
            label="Expanded nodes"
        )

        # Planned path

        self.path_artist, = self.ax.plot(
            [], [],
            color="darkorange",
            linewidth=2.5,
            label="Planned A* path"
        )

        # Actual trajectory

        self.trajectory_artist, = self.ax.plot(
            [], [],
            color="purple",
            linewidth=2,
            label="Actual trajectory"
        )

        # Robot position

        self.robot_artist, = self.ax.plot(
            [], [],
            "o",
            color="green",
            markersize=11,
            label="Robot"
        )

        self.heading_artist, = self.ax.plot(
            [], [],
            color="green",
            linewidth=3
        )

        # Selected goal

        self.goal_artist, = self.ax.plot(
            [], [],
            "*",
            color="red",
            markersize=16,
            label="Selected goal"
        )

        self.active_goal_artist, = self.ax.plot(
            [], [],
            "x",
            color="darkred",
            markersize=12,
            label="Active goal"
        )

        handles, labels = (
            self.ax.get_legend_handles_labels()
        )

        handles.extend([
            Patch(
                facecolor="#263238",
                label="Obstacle"
            ),
            Patch(
                facecolor="#cbd5e1",
                label="Safety zone"
            )
        ])

        self.ax.legend(
            handles=handles,
            loc="upper right",
            fontsize=8
        )

        # Right-side information panel

        self.info_text = self.fig.text(
            0.73, 0.85,
            "",
            fontsize=10,
            verticalalignment="top",
            family="monospace"
        )

        self.notice_text = self.fig.text(
            0.08, 0.12,
            self.notice,
            fontsize=10
        )

        # Buttons

        send_ax = self.fig.add_axes(
            [0.06, 0.035, 0.16, 0.06]
        )

        cancel_ax = self.fig.add_axes(
            [0.24, 0.035, 0.16, 0.06]
        )

        reset_ax = self.fig.add_axes(
            [0.42, 0.035, 0.16, 0.06]
        )

        save_ax = self.fig.add_axes(
            [0.78, 0.035, 0.16, 0.06]
        )

        graph_ax = self.fig.add_axes(
            [0.60, 0.035, 0.16, 0.06]
        )

        self.graph_button = Button(
            graph_ax, "Show Graphs"
        )

        self.graph_button.on_clicked(
            self.show_graphs
        )

        self.send_button = Button(
            send_ax, "Send Goal"
        )

        self.cancel_button = Button(
            cancel_ax, "Cancel"
        )

        self.reset_button = Button(
            reset_ax, "Reset View"
        )

        self.save_button = Button(
            save_ax, "Save Results"
        )

        self.send_button.on_clicked(
            self.send_goal
        )

        self.cancel_button.on_clicked(
            self.cancel_navigation
        )

        self.reset_button.on_clicked(
            self.reset_view
        )

        self.save_button.on_clicked(
            self.save_results
        )

        self.fig.canvas.mpl_connect(
            "button_press_event",
            self.on_click
        )

        self.fig.canvas.mpl_connect(
            "close_event",
            self.on_close
        )

    def on_click(self, event):

        if event.inaxes != self.ax:
            return

        if event.button != 1:
            return

        if event.xdata is None or event.ydata is None:
            return

        try:

            row, col = self.grid.world_to_grid(
                event.xdata,
                event.ydata
            )

        except ValueError:

            self.notice = "Goal outside map."

            return

        if not self.grid.is_free(row, col):

            self.notice = (
                "Invalid goal: obstacle or safety zone."
            )

            return

        self.selected_goal = self.grid.grid_to_world(
            row, col
        )

        x, y = self.selected_goal

        self.notice = (
            f"Selected goal: ({x:.2f}, {y:.2f})"
        )

    def send_goal(self, event):

        if self.selected_goal is None:

            self.notice = "Select a goal first."

            return

        if self.tracking:

            self.notice = (
                "Cancel current navigation first."
            )

            return

        if (
            self.last_odom is None
            or time.monotonic() - self.last_odom > 1.0
        ):

            self.notice = "Robot odometry unavailable."

            return

        if self.goal_pub.get_subscription_count() == 0:

            self.notice = "A* planner unavailable."

            return

        if self.cancel_pub.get_subscription_count() == 0:

            self.notice = "Path follower unavailable."

            return

        active_states = {
            "ALIGNING",
            "FOLLOWING",
            "OBSTACLE_STOP",
            "SENSOR_TIMEOUT"
        }

        if self.navigation_status in active_states:

            self.notice = (
                "Robot already navigating. Cancel first."
            )

            return

        x, y = self.selected_goal

        msg = PoseStamped()

        msg.header.frame_id = "world"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0

        self.active_goal = self.selected_goal

        self.trajectory = [self.robot]
        self.planned_path = []
        self.expanded_nodes = []

        self.metrics = {}

        self.travelled_distance = 0.0
        self.navigation_time = 0.0

        self.navigation_start = time.monotonic()

        self.initial_completed_goals = self.completed_goals
        self.navigation_confirmed = False
        self.samples = []

        self.tracking = True

        self.goal_pub.publish(msg)

        self.notice = (
            f"Goal sent: ({x:.2f}, {y:.2f})"
        )

    def cancel_navigation(self, event):

        msg = Bool()
        msg.data = True

        self.cancel_pub.publish(msg)

        self.notice = "Cancellation requested."

    def reset_view(self, event):

        if self.tracking:

            self.notice = "Cancel navigation before reset."

            return

        self.selected_goal = None
        self.active_goal = None

        self.trajectory = []
        self.planned_path = []
        self.expanded_nodes = []

        self.metrics = {}

        self.travelled_distance = 0.0
        self.navigation_time = 0.0

        self.samples = []

        self.notice = "Visualization reset."

    def save_image(self, event):

        results_dir = (
            Path.home()
            / ".local"
            / "share"
            / "robopath"
            / "astar_results"
        )

        results_dir.mkdir(
            parents=True,
            exist_ok=True
        )

        timestamp = time.strftime(
            "%Y%m%d_%H%M%S"
        )

        filename = (
            results_dir
            / f"astar_navigation_{timestamp}.png"
        )

        self.fig.savefig(
            filename,
            dpi=200,
            bbox_inches="tight"
        )

        self.notice = f"Saved: {filename.name}"

        print(f"Result saved: {filename}")

    def update_line(self, artist, points):

        if points:

            x, y = zip(*points)

            artist.set_data(x, y)

        else:

            artist.set_data([], [])

    def refresh_gui(self):

        if self.robot is not None:

            x, y = self.robot

            self.robot_artist.set_data(
                [x], [y]
            )

            self.heading_artist.set_data(
                [
                    x,
                    x + 0.30 * math.cos(self.yaw)
                ],
                [
                    y,
                    y + 0.30 * math.sin(self.yaw)
                ]
            )

        self.update_line(
            self.path_artist,
            self.planned_path
        )

        self.update_line(
            self.trajectory_artist,
            self.trajectory
        )

        if self.expanded_nodes:

            self.expanded_artist.set_offsets(
                np.asarray(self.expanded_nodes)
            )

        else:

            self.expanded_artist.set_offsets(
                np.empty((0, 2))
            )

        if self.selected_goal:

            x, y = self.selected_goal

            self.goal_artist.set_data(
                [x], [y]
            )

        else:

            self.goal_artist.set_data([], [])

        if self.active_goal:

            x, y = self.active_goal

            self.active_goal_artist.set_data(
                [x], [y]
            )

        else:

            self.active_goal_artist.set_data([], [])

        distance_to_goal = 0.0

        if self.robot and self.active_goal:

            distance_to_goal = math.hypot(
                self.active_goal[0] - self.robot[0],
                self.active_goal[1] - self.robot[1]
            )

        if self.tracking:

            self.navigation_time = (
                time.monotonic()
                - self.navigation_start
            )

        planning_time = self.metrics.get(
            "planning_time_ms", 0.0
        )

        planned_length = self.metrics.get(
            "path_length_m", 0.0
        )

        expanded = self.metrics.get(
            "expanded_nodes", 0
        )

        robot_text = (
            f"({self.robot[0]:.2f}, "
            f"{self.robot[1]:.2f})"
            if self.robot
            else "Waiting"
        )

        odom_fresh = (
            self.last_odom is not None
            and time.monotonic() - self.last_odom <= 1.0
        )

        ratio = (
            100.0 * planned_length / self.travelled_distance
            if self.travelled_distance > 0.001
            and planned_length > 0.0
            else None
        )

        ratio_text = (
            f"{ratio:.1f}%"
            if ratio is not None
            else "N/A"
        )

        self.info_text.set_text(
            "NAVIGATION STATUS\n"
            "------------------------\n"
            f"Planner: {self.planner_status}\n"
            f"Robot: {self.navigation_status}\n"
            f"Odometry: {'LIVE' if odom_fresh else 'STALE'}\n\n"
            f"Position: {robot_text}\n"
            f"Completed goals: {self.completed_goals}\n"
            f"Waypoint: {self.waypoint_index}/"
            f"{self.total_waypoints}\n\n"
            "PERFORMANCE\n"
            "------------------------\n"
            f"Planning: {planning_time:.2f} ms\n"
            f"Expanded nodes: {expanded}\n"
            f"Planned path: {planned_length:.2f} m\n"
            f"Travelled: {self.travelled_distance:.2f} m\n"
            f"Remaining: {distance_to_goal:.2f} m\n"
            f"Elapsed: {self.navigation_time:.1f} s\n"
            f"Path ratio: {ratio_text}"
        )

        self.notice_text.set_text(
            self.notice
        )

        self.fig.canvas.draw_idle()

    def tracking_error(self, x, y):

        if not self.planned_path:
            return float("nan")

        if len(self.planned_path) == 1:

            px, py = self.planned_path[0]

            return math.hypot(x - px, y - py)

        minimum = float("inf")

        for a, b in zip(
            self.planned_path[:-1],
            self.planned_path[1:]
        ):

            ax, ay = a
            bx, by = b

            dx = bx - ax
            dy = by - ay

            length_squared = dx * dx + dy * dy

            if length_squared == 0:

                distance = math.hypot(
                    x - ax, y - ay
                )

            else:

                t = (
                    (x - ax) * dx
                    + (y - ay) * dy
                ) / length_squared

                t = max(0.0, min(1.0, t))

                nearest_x = ax + t * dx
                nearest_y = ay + t * dy

                distance = math.hypot(
                    x - nearest_x,
                    y - nearest_y
                )

            minimum = min(minimum, distance)

        return minimum

    def performance_summary(self):

        planned = self.metrics.get(
            "path_length_m", 0.0
        )

        goal_error = None

        if self.robot and self.active_goal:

            goal_error = math.hypot(
                self.robot[0] - self.active_goal[0],
                self.robot[1] - self.active_goal[1]
            )

        errors = [
            self.tracking_error(
                s["x_m"], s["y_m"]
            )
            for s in self.samples
        ]

        errors = [
            e for e in errors
            if math.isfinite(e)
        ]

        ratio = None

        if self.travelled_distance > 0.001 and planned > 0:

            ratio = (
                100.0 * planned
                / self.travelled_distance
            )

        return {
            "algorithm": "A*",
            "navigation_status": self.navigation_status,
            "completed_goals": self.completed_goals,
            "goal": self.active_goal,
            "robot_position": self.robot,
            "planning_time_ms": self.metrics.get(
                "planning_time_ms"
            ),
            "expanded_nodes": self.metrics.get(
                "expanded_nodes"
            ),
            "planned_path_m": planned,
            "travelled_distance_m": self.travelled_distance,
            "navigation_time_s": self.navigation_time,
            "goal_error_m": goal_error,
            "path_length_ratio_percent": ratio,
            "mean_tracking_error_m": (
                sum(errors) / len(errors)
                if errors else None
            ),
            "max_tracking_error_m": (
                max(errors) if errors else None
            ),
            "sample_count": len(self.samples)
        }

    def create_graphs(self):

        if not self.samples:
            return None

        samples = list(self.samples)

        t = [s["time_s"] for s in samples]

        fig, axes = plt.subplots(
            2, 3, figsize=(14, 8)
        )

        fig.suptitle(
            "RoboPath Lab | A* Performance Analysis",
            fontsize=16,
            fontweight="bold"
        )

        ax = axes[0, 0]

        ax.plot(
            t,
            [s["distance_to_goal_m"] for s in samples],
            color="royalblue"
        )

        ax.set_title("Distance to Goal")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Distance (m)")

        ax = axes[0, 1]

        ax.plot(
            t,
            [s["linear_velocity_mps"] for s in samples],
            color="green"
        )

        ax.set_title("Linear Velocity")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Velocity (m/s)")

        ax = axes[0, 2]

        ax.plot(
            t,
            [s["angular_velocity_radps"] for s in samples],
            color="darkorange"
        )

        ax.set_title("Angular Velocity")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Velocity (rad/s)")

        ax = axes[1, 0]

        ax.plot(
            t,
            [s["travelled_distance_m"] for s in samples],
            color="purple"
        )

        ax.set_title("Travelled Distance")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Distance (m)")

        ax = axes[1, 1]

        if self.planned_path:

            px, py = zip(*self.planned_path)

            ax.plot(
                px, py,
                color="darkorange",
                linewidth=2,
                label="Planned"
            )

        ax.plot(
            [s["x_m"] for s in samples],
            [s["y_m"] for s in samples],
            color="purple",
            linewidth=2,
            label="Actual"
        )

        ax.set_title("Trajectory Comparison")
        ax.set_xlabel("X (m)")
        ax.set_ylabel("Y (m)")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend()

        ax = axes[1, 2]

        errors = [
            self.tracking_error(
                s["x_m"], s["y_m"]
            )
            for s in samples
        ]

        ax.plot(t, errors, color="crimson")

        ax.set_title("Path Tracking Error")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Error (m)")

        for ax in axes.flat:
            ax.grid(alpha=0.25)

        fig.tight_layout(
            rect=[0, 0, 1, 0.95]
        )

        return fig

    def show_graphs(self, event):

        if self.tracking:

            self.notice = "Wait until navigation finishes."

            return

        fig = self.create_graphs()

        if fig is None:

            self.notice = "No recorded navigation data."

            return

        fig.show()

    def save_results(self, event):

        if self.tracking:

            self.notice = "Finish navigation before saving."

            return

        if not self.samples:

            self.notice = "No navigation data to save."

            return

        timestamp = time.strftime("%Y%m%d_%H%M%S")

        directory = (
            Path.home()
            / ".local"
            / "share"
            / "robopath"
            / "astar_results"
            / f"run_{timestamp}"
        )

        directory.mkdir(
            parents=True,
            exist_ok=False
        )

        self.fig.savefig(
            directory / "navigation_map.png",
            dpi=200,
            bbox_inches="tight"
        )

        fig = self.create_graphs()

        if fig is not None:

            fig.savefig(
                directory / "performance_graphs.png",
                dpi=200,
                bbox_inches="tight"
            )

            plt.close(fig)

        rows = []

        for sample in self.samples:

            row = dict(sample)

            error = self.tracking_error(
                row["x_m"], row["y_m"]
            )

            row["tracking_error_m"] = (
                error if math.isfinite(error) else None
            )

            rows.append(row)

        with open(
            directory / "navigation_data.csv",
            "w",
            newline=""
        ) as output:

            writer = csv.DictWriter(
                output,
                fieldnames=list(rows[0].keys())
            )

            writer.writeheader()
            writer.writerows(rows)

        with open(
            directory / "metrics.json",
            "w"
        ) as output:

            json.dump(
                self.performance_summary(),
                output,
                indent=4,
                allow_nan=False
            )

        self.notice = f"Results saved: {directory.name}"

        print(f"Results saved to: {directory}")

    def on_close(self, event):

        # Request a stop when closing during navigation.

        if self.tracking:
            self.cancel_navigation(None)

    def run(self):

        plt.show(block=False)

        while (
            rclpy.ok()
            and plt.fignum_exists(self.fig.number)
        ):

            rclpy.spin_once(
                self,
                timeout_sec=0.01
            )

            self.refresh_gui()

            plt.pause(0.03)


def main():

    rclpy.init()

    node = None

    try:

        node = AStarLiveGUI()

        node.run()

    except KeyboardInterrupt:

        if node is not None and rclpy.ok():

            node.cancel_navigation(None)

    finally:

        if node is not None:

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()

        plt.close("all")


if __name__ == "__main__":

    main()
