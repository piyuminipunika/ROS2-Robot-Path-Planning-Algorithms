#!/usr/bin/env python3
"""ROS 2 A* global path planner for RoboPath Lab."""

import json
import math
import time
from pathlib import Path

import rclpy

from rclpy.node import Node

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    qos_profile_sensor_data
)

from ament_index_python.packages import (
    get_package_share_directory
)

from geometry_msgs.msg import PoseStamped

from nav_msgs.msg import (
    Odometry,
    OccupancyGrid as OccupancyGridMsg,
    Path as PathMsg
)

from std_msgs.msg import String

from .occupancy_grid import OccupancyGrid
from .astar_algorithm import AStarPlanner


class AStarPlannerNode(Node):

    def __init__(self):

        super().__init__("astar_planner")

        default_world = (
            Path(get_package_share_directory(
                "diff_drive_description"
            ))
            / "worlds"
            / "my_world.sdf"
        )

        self.declare_parameter(
            "world_file", str(default_world)
        )

        self.declare_parameter(
            "resolution", 0.1
        )

        self.declare_parameter(
            "inflation_radius", 0.25
        )

        self.declare_parameter(
            "odom_timeout", 1.0
        )

        world_file = self.get_parameter(
            "world_file"
        ).value

        resolution = self.get_parameter(
            "resolution"
        ).value

        inflation_radius = self.get_parameter(
            "inflation_radius"
        ).value

        self.odom_timeout = self.get_parameter(
            "odom_timeout"
        ).value

        self.grid = OccupancyGrid(
            world_file,
            resolution=resolution,
            inflation_radius=inflation_radius
        )

        self.planner = AStarPlanner(self.grid)

        self.robot_position = None
        self.last_odom_time = None
        self.status = "WAITING_FOR_ODOMETRY"
        self.plan_id = 0

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Publishers

        self.map_pub = self.create_publisher(
            OccupancyGridMsg,
            "/map",
            map_qos
        )

        self.path_pub = self.create_publisher(
            PathMsg,
            "/astar/path",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/astar/status",
            10
        )

        self.metrics_pub = self.create_publisher(
            String,
            "/astar/metrics",
            10
        )

        self.expanded_pub = self.create_publisher(
            PathMsg,
            "/astar/expanded_nodes",
            10
        )

        # Subscribers

        self.odom_sub = self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.goal_sub = self.create_subscription(
            PoseStamped,
            "/astar/goal",
            self.goal_callback,
            10
        )

        self.status_timer = self.create_timer(
            0.5,
            self.publish_status
        )

        self.publish_map()

        self.get_logger().info(
            "RoboPath A* Planner started"
        )

        self.get_logger().info(
            f"World file: {world_file}"
        )

        self.get_logger().info(
            "Waiting for robot odometry and goal"
        )

    def odom_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if not (
            math.isfinite(x)
            and math.isfinite(y)
        ):
            return

        self.robot_position = (x, y)

        self.last_odom_time = time.monotonic()

        if self.status == "WAITING_FOR_ODOMETRY":

            self.set_status("READY")

    def publish_map(self):

        msg = OccupancyGridMsg()

        msg.header.frame_id = "world"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        msg.info.map_load_time = msg.header.stamp

        msg.info.resolution = float(
            self.grid.resolution
        )

        msg.info.width = self.grid.width
        msg.info.height = self.grid.height

        msg.info.origin.position.x = (
            self.grid.x_min
        )

        msg.info.origin.position.y = (
            self.grid.y_min
        )

        msg.info.origin.orientation.w = 1.0

        msg.data = (
            self.grid.inflated_grid
            .astype("int8")
            .flatten()
            .tolist()
        )

        self.map_pub.publish(msg)

        self.get_logger().info(
            "Inflated occupancy map published"
        )

    def publish_status(self):

        msg = String()
        msg.data = self.status

        self.status_pub.publish(msg)

    def set_status(self, status):

        self.status = status

        self.publish_status()

        self.get_logger().info(
            f"Status: {status}"
        )

    def make_path_message(self, points):

        msg = PathMsg()

        msg.header.frame_id = "world"

        msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        for x, y in points:

            pose = PoseStamped()

            pose.header = msg.header

            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)

            pose.pose.orientation.w = 1.0

            msg.poses.append(pose)

        return msg

    def publish_empty_path(self):

        self.path_pub.publish(
            self.make_path_message([])
        )

        self.expanded_pub.publish(
            self.make_path_message([])
        )

    def publish_metrics(
        self,
        start=None,
        goal=None,
        path=None
    ):

        metrics = {
            "plan_id": self.plan_id,
            "status": self.status,
            "start": start,
            "goal": goal,
            "planning_time_ms":
                self.planner.planning_time * 1000,
            "path_length_m":
                self.planner.path_cost,
            "expanded_nodes":
                len(self.planner.expanded_nodes),
            "path_cells":
                len(path) if path else 0
        }

        msg = String()

        msg.data = json.dumps(metrics)

        self.metrics_pub.publish(msg)

    def reject_goal(self, status):

        self.publish_empty_path()

        self.set_status(status)

        self.publish_metrics()

    def goal_callback(self, msg):

        self.plan_id += 1

        self.planner.expanded_nodes.clear()
        self.planner.planning_time = 0.0
        self.planner.path_cost = 0.0

        if msg.header.frame_id != "world":

            self.reject_goal("INVALID_FRAME")

            return

        if self.robot_position is None:

            self.reject_goal(
                "WAITING_FOR_ODOMETRY"
            )

            return

        if (
            time.monotonic() - self.last_odom_time
            > self.odom_timeout
        ):

            self.reject_goal("ODOMETRY_STALE")

            return

        start_world = self.robot_position

        goal_world = (
            msg.pose.position.x,
            msg.pose.position.y
        )

        if not all(
            math.isfinite(v)
            for v in goal_world
        ):

            self.reject_goal("INVALID_GOAL")

            return

        self.get_logger().info(
            f"New goal: {goal_world}"
        )

        self.get_logger().info(
            f"Robot position: {start_world}"
        )

        try:

            start_cell = self.grid.world_to_grid(
                *start_world
            )

        except ValueError:

            self.reject_goal("INVALID_START")

            return

        try:

            goal_cell = self.grid.world_to_grid(
                *goal_world
            )

        except ValueError:

            self.reject_goal("INVALID_GOAL")

            return

        self.set_status("PLANNING")

        path = self.planner.plan(
            start_cell,
            goal_cell
        )

        expanded_world = [
            self.grid.grid_to_world(row, col)
            for row, col
            in self.planner.expanded_nodes
        ]

        self.expanded_pub.publish(
            self.make_path_message(
                expanded_world
            )
        )

        if path is None:

            self.path_pub.publish(
                self.make_path_message([])
            )

            self.set_status(
                self.planner.status
            )

            self.publish_metrics(
                start_world,
                goal_world
            )

            return

        world_path = self.planner.path_to_world(
            path
        )

        self.path_pub.publish(
            self.make_path_message(world_path)
        )

        self.set_status("PATH_FOUND")

        self.publish_metrics(
            start_world,
            goal_world,
            path
        )

        self.get_logger().info(
            f"Path cells: {len(path)}"
        )

        self.get_logger().info(
            f"Path length: "
            f"{self.planner.path_cost:.3f} m"
        )

        self.get_logger().info(
            f"Planning time: "
            f"{self.planner.planning_time * 1000:.3f} ms"
        )

        self.get_logger().info(
            f"Expanded nodes: "
            f"{len(self.planner.expanded_nodes)}"
        )


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = AStarPlannerNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()
