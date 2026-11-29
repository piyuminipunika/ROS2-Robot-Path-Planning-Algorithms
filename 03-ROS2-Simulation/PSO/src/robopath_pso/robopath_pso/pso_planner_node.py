"""ROS 2 global path planner using Particle Swarm Optimization."""

import json
import time
import threading

from pathlib import Path
from queue import Queue, Empty

import numpy as np

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from std_msgs.msg import String, Bool

from ament_index_python.packages import (
    get_package_share_directory,
)

from .occupancy_grid import OccupancyGrid
from .pso_algorithm import PSOPlanner


class PSOPlannerNode(Node):

    def __init__(self):

        super().__init__("pso_planner")

        world_file = (
            Path(
                get_package_share_directory(
                    "diff_drive_description"
                )
            )
            / "worlds"
            / "my_world.sdf"
        )

        self.grid = OccupancyGrid(
            world_file,
            resolution=0.1,
            inflation_radius=0.25,
        )

        self.planner = PSOPlanner(
            self.grid,
            num_particles=50,
            max_iterations=150,
            num_waypoints=5,
            seed=42,
        )

        self.robot_position = None
        self.last_odom = None

        self.busy = False
        self.cancelled = False
        self.planning_start = None

        self.status = "WAITING_FOR_ODOMETRY"

        self.results = Queue()

        # Publishers.

        self.path_pub = self.create_publisher(
            PathMsg, "/pso/path", 10
        )

        self.status_pub = self.create_publisher(
            String, "/pso/status", 10
        )

        self.metrics_pub = self.create_publisher(
            String, "/pso/metrics", 10
        )

        self.convergence_pub = self.create_publisher(
            String, "/pso/convergence", 10
        )

        # Subscribers.

        self.odom_sub = self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            "/pso/goal",
            self.goal_callback,
            10,
        )

        self.cancel_sub = self.create_subscription(
            Bool,
            "/pso/cancel",
            self.cancel_callback,
            10,
        )

        self.result_timer = self.create_timer(
            0.1, self.check_result
        )

        self.status_timer = self.create_timer(
            0.5, self.publish_status
        )

        self.get_logger().info(
            "PSO Planner Node initialized"
        )

    def publish_status(self):

        msg = String()
        msg.data = self.status

        self.status_pub.publish(msg)

    def set_status(self, status):

        self.status = status

        self.publish_status()

        self.get_logger().info(status)

    def odom_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        position = msg.pose.pose.position

        point = np.array([
            position.x,
            position.y,
        ])

        if not np.isfinite(point).all():
            return

        self.robot_position = point
        self.last_odom = time.monotonic()

        if self.status == "WAITING_FOR_ODOMETRY":

            self.set_status("READY")

    def odom_is_fresh(self):

        return (
            self.robot_position is not None
            and self.last_odom is not None
            and time.monotonic() - self.last_odom < 1.0
        )

    def clear_path(self):

        msg = PathMsg()

        msg.header.frame_id = "world"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        self.path_pub.publish(msg)

    def goal_callback(self, msg):

        if self.busy:

            self.get_logger().warning(
                "Planner busy. Goal ignored."
            )

            return

        self.clear_path()

        if msg.header.frame_id != "world":

            self.set_status("INVALID_GOAL_FRAME")
            return

        if not self.odom_is_fresh():

            self.set_status("ODOMETRY_UNAVAILABLE")
            return

        start = self.robot_position.copy()

        goal = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
        ])

        if not self.planner.checker.is_point_free(start):

            self.set_status("INVALID_START")
            return

        if not self.planner.checker.is_point_free(goal):

            self.set_status("INVALID_GOAL")
            return

        self.busy = True
        self.cancelled = False
        self.planning_start = start.copy()

        self.set_status("OPTIMIZING")

        self.get_logger().info(
            f"Planning from {start} to {goal}"
        )

        def worker():

            try:

                path = self.planner.plan(
                    start,
                    goal,
                    verbose=False,
                )

                self.results.put((
                    "success",
                    path,
                    self.planner.get_metrics(),
                    self.planner.convergence_history.copy(),
                ))

            except Exception as exc:

                self.results.put((
                    "error",
                    str(exc),
                    None,
                    None,
                ))

        threading.Thread(
            target=worker,
            daemon=True,
        ).start()

    def cancel_callback(self, msg):

        if not msg.data:
            return

        self.cancelled = True

        self.clear_path()

        if self.busy:

            self.set_status("CANCELLING")

        else:

            self.set_status("CANCELLED")

    def check_result(self):

        try:

            result_type, result, metrics, history = (
                self.results.get_nowait()
            )

        except Empty:

            return

        self.busy = False

        if self.cancelled:

            self.set_status("CANCELLED")
            return

        if result_type == "error":

            self.get_logger().error(result)

            self.set_status("PLANNING_ERROR")
            return

        path = result

        metrics_msg = String()

        metrics_msg.data = json.dumps(
            metrics,
            allow_nan=False,
        )

        self.metrics_pub.publish(metrics_msg)

        convergence_msg = String()

        convergence_msg.data = json.dumps(
            history,
            allow_nan=False,
        )

        self.convergence_pub.publish(
            convergence_msg
        )

        if path is None:

            self.set_status(self.planner.status)
            return

        if not self.odom_is_fresh():

            self.set_status("ODOMETRY_UNAVAILABLE")
            return

        displacement = np.linalg.norm(
            self.robot_position - self.planning_start
        )

        if displacement > 0.05:

            self.set_status("START_POSITION_CHANGED")
            return

        # Validate connection from current robot
        # position to the planned starting point.

        if not self.planner.checker.is_segment_free(
            self.robot_position,
            path[0],
        ):

            self.set_status("INVALID_PATH")
            return

        # Final collision validation.

        if not self.planner.checker.is_path_free(path):

            self.set_status("INVALID_PATH")
            return

        self.publish_path(path)

        self.set_status("PATH_FOUND")

        self.get_logger().info(
            f"Path length: "
            f"{metrics['path_length_m']:.3f} m | "
            f"Fitness: {metrics['fitness']:.4f} | "
            f"Planning time: "
            f"{metrics['planning_time_ms']:.2f} ms"
        )

    def publish_path(self, path):

        msg = PathMsg()

        msg.header.frame_id = "world"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        for point in path:

            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = float(point[0])
            pose.pose.position.y = float(point[1])
            pose.pose.position.z = 0.0

            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        self.path_pub.publish(msg)


def main(args=None):

    rclpy.init(args=args)

    node = PSOPlannerNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
