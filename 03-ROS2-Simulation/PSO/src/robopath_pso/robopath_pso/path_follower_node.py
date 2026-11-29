"""Waypoint tracking controller for PSO autonomous navigation."""

import math
import time

import numpy as np

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool


class PSOPathFollower(Node):

    def __init__(self):

        super().__init__("pso_path_follower")

        # Controller configuration.
        self.max_linear = 0.15
        self.max_angular = 0.5

        self.linear_gain = 0.8
        self.angular_gain = 1.5

        self.waypoint_tolerance = 0.03
        self.goal_tolerance = 0.05

        self.heading_threshold = 0.15

        self.stop_distance = 0.30
        self.resume_distance = 0.40

        self.sensor_timeout = 1.0
        self.boundary_limit = 4.70

        # Robot state.
        self.robot_position = None
        self.robot_yaw = None

        self.last_odom = None
        self.last_scan = None

        self.front_distance = None
        self.obstacle_blocked = False

        # Navigation state.
        self.path = []
        self.waypoint_index = 0
        self.completed_goals = 0

        self.active = False
        self.status = "READY"

        # Publishers.
        self.cmd_pub = self.create_publisher(
            Twist,
            "/cmd_vel",
            10,
        )

        self.status_pub = self.create_publisher(
            String,
            "/pso/navigation_status",
            10,
        )

        # Subscribers.
        self.odom_sub = self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data,
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/lidar",
            self.scan_callback,
            qos_profile_sensor_data,
        )

        self.path_sub = self.create_subscription(
            Path,
            "/pso/path",
            self.path_callback,
            10,
        )

        self.cancel_sub = self.create_subscription(
            Bool,
            "/pso/cancel",
            self.cancel_callback,
            10,
        )

        self.control_timer = self.create_timer(
            0.1,
            self.control_step,
        )

        self.status_timer = self.create_timer(
            0.5,
            self.publish_status,
        )

        self.get_logger().info(
            "PSO Path Follower initialized"
        )

    @staticmethod
    def normalize_angle(angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle),
        )

    def odom_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        position = msg.pose.pose.position
        q = msg.pose.pose.orientation

        values = np.array([
            position.x,
            position.y,
            q.x,
            q.y,
            q.z,
            q.w,
        ])

        if not np.isfinite(values).all():
            return

        norm = np.linalg.norm(values[2:])

        if norm < 1e-9:
            return

        qx, qy, qz, qw = values[2:] / norm

        self.robot_position = np.array([
            position.x,
            position.y,
        ])

        self.robot_yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )

        self.last_odom = time.monotonic()

    def scan_callback(self, msg):

        ranges = np.asarray(
            msg.ranges,
            dtype=float,
        )

        angles = (
            msg.angle_min
            + np.arange(len(ranges))
            * msg.angle_increment
        )

        # Front sector: +/- 35 degrees.
        front_mask = (
            np.abs(angles)
            <= math.radians(35.0)
        )

        # Positive infinity represents no return.
        usable = (
            (
                np.isfinite(ranges)
                & (ranges >= 0.0)
                & (ranges <= msg.range_max)
            )
            | np.isposinf(ranges)
        )

        front = ranges[
            front_mask & usable
        ]

        if len(front) == 0:

            self.front_distance = None
            return

        self.front_distance = float(
            np.min(front)
        )

        self.last_scan = time.monotonic()

        if self.front_distance <= self.stop_distance:

            self.obstacle_blocked = True

        elif self.front_distance >= self.resume_distance:

            self.obstacle_blocked = False

    def sensors_are_fresh(self):

        now = time.monotonic()

        return (
            self.robot_position is not None
            and self.robot_yaw is not None
            and self.front_distance is not None
            and self.last_odom is not None
            and self.last_scan is not None
            and now - self.last_odom
                < self.sensor_timeout
            and now - self.last_scan
                < self.sensor_timeout
        )

    def stop_robot(self):

        self.cmd_pub.publish(Twist())

    def publish_status(self):

        msg = String()

        msg.data = (
            f"{self.status}|"
            f"{self.completed_goals}|"
            f"{self.waypoint_index}|"
            f"{len(self.path)}"
        )

        self.status_pub.publish(msg)

    def set_status(self, status):

        if self.status != status:

            self.status = status

            self.get_logger().info(status)

            self.publish_status()

    def path_callback(self, msg):

        self.stop_robot()

        self.active = False
        self.path = []
        self.waypoint_index = 0

        if msg.header.frame_id != "world":

            self.set_status("INVALID_PATH")
            return

        if not msg.poses:

            self.set_status("WAITING_FOR_PATH")
            return

        path = []

        for pose in msg.poses:

            if pose.header.frame_id != "world":

                self.set_status("INVALID_PATH")
                return

            point = np.array([
                pose.pose.position.x,
                pose.pose.position.y,
            ])

            if not np.isfinite(point).all():

                self.set_status("INVALID_PATH")
                return

            if np.any(
                np.abs(point) >= self.boundary_limit
            ):

                self.set_status("INVALID_PATH")
                return

            path.append(point)

        if not self.sensors_are_fresh():

            self.set_status("SENSOR_TIMEOUT")
            return

        if np.linalg.norm(
            self.robot_position - path[0]
        ) > 0.10:

            self.set_status("INVALID_PATH")
            return

        self.path = path

        self.waypoint_index = 0
        self.active = True

        self.set_status("ALIGNING")

        self.get_logger().info(
            f"Received path with "
            f"{len(self.path)} points"
        )

    def cancel_callback(self, msg):

        if not msg.data:
            return

        self.active = False
        self.path = []
        self.waypoint_index = 0

        self.stop_robot()

        self.set_status("CANCELLED")

    def finish_goal(self):

        self.active = False

        self.completed_goals += 1

        self.waypoint_index = len(self.path)

        self.stop_robot()

        self.set_status("GOAL_REACHED")

        self.get_logger().info(
            f"Completed goals: "
            f"{self.completed_goals}"
        )

    def control_step(self):

        if not self.active:

            self.stop_robot()
            return

        if not self.sensors_are_fresh():

            self.stop_robot()

            self.set_status("SENSOR_TIMEOUT")
            return

        if np.any(
            np.abs(self.robot_position)
            >= self.boundary_limit
        ):

            self.active = False

            self.stop_robot()

            self.set_status("BOUNDARY_STOP")
            return

        # Advance completed waypoints.
        while self.waypoint_index < len(self.path):

            target = self.path[
                self.waypoint_index
            ]

            distance = float(
                np.linalg.norm(
                    target - self.robot_position
                )
            )

            is_final = (
                self.waypoint_index
                == len(self.path) - 1
            )

            tolerance = (
                self.goal_tolerance
                if is_final
                else self.waypoint_tolerance
            )

            if distance > tolerance:
                break

            self.waypoint_index += 1

        if self.waypoint_index >= len(self.path):

            self.finish_goal()
            return

        if self.obstacle_blocked:

            self.stop_robot()

            self.set_status("OBSTACLE_STOP")
            return

        target = self.path[
            self.waypoint_index
        ]

        delta = target - self.robot_position

        distance = float(
            np.linalg.norm(delta)
        )

        desired_heading = math.atan2(
            delta[1],
            delta[0],
        )

        heading_error = self.normalize_angle(
            desired_heading - self.robot_yaw
        )

        angular_velocity = float(
            np.clip(
                self.angular_gain * heading_error,
                -self.max_angular,
                self.max_angular,
            )
        )

        cmd = Twist()

        if abs(heading_error) > self.heading_threshold:

            cmd.linear.x = 0.0
            cmd.angular.z = angular_velocity

            self.set_status("ALIGNING")

        else:

            linear_velocity = min(
                self.max_linear,
                self.linear_gain * distance,
            )

            linear_velocity *= max(
                0.0,
                math.cos(heading_error),
            )

            cmd.linear.x = float(
                linear_velocity
            )

            cmd.angular.z = angular_velocity

            self.set_status("FOLLOWING")

        self.cmd_pub.publish(cmd)


def main(args=None):

    rclpy.init(args=args)

    node = PSOPathFollower()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.stop_robot()

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
