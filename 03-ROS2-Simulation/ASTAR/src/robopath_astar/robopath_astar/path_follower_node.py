#!/usr/bin/env python3
"""A* waypoint following controller for RoboPath Lab."""

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool


class PathFollowerNode(Node):

    def __init__(self):

        super().__init__("astar_path_follower")

        # Controller parameters

        self.max_linear = 0.15
        self.max_angular = 0.50

        self.k_linear = 1.5
        self.k_angular = 1.5

        self.waypoint_tolerance = 0.04
        self.goal_tolerance = 0.05
        self.heading_tolerance = 0.15

        self.stop_distance = 0.25
        self.sensor_timeout = 1.0

        # Robot state

        self.x = None
        self.y = None
        self.yaw = None

        self.last_odom = None
        self.last_scan = None

        self.front_distance = None
        self.visible_distance = None

        # Navigation state

        self.path = []
        self.waypoint_index = 0
        self.active = False

        self.status = "IDLE"
        self.completed_goals = 0

        # Publishers

        self.cmd_pub = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/astar/navigation_status",
            10
        )

        # Subscribers

        self.odom_sub = self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/lidar",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.path_sub = self.create_subscription(
            Path,
            "/astar/path",
            self.path_callback,
            10
        )

        self.cancel_sub = self.create_subscription(
            Bool,
            "/astar/cancel",
            self.cancel_callback,
            10
        )

        # 10 Hz control loop

        self.timer = self.create_timer(
            0.1,
            self.control_loop
        )

        self.status_timer = self.create_timer(
            0.5,
            self.publish_status
        )

        self.get_logger().info(
            "A* Path Following Controller started"
        )

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def clamp(self, value, minimum, maximum):

        return max(
            minimum,
            min(maximum, value)
        )

    def odom_callback(self, msg):

        if msg.header.frame_id != "world":
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        values = [
            p.x, p.y,
            q.x, q.y, q.z, q.w
        ]

        if not all(
            math.isfinite(v) for v in values
        ):
            return

        self.x = p.x
        self.y = p.y

        siny = 2.0 * (
            q.w * q.z + q.x * q.y
        )

        cosy = 1.0 - 2.0 * (
            q.y * q.y + q.z * q.z
        )

        self.yaw = math.atan2(siny, cosy)

        self.last_odom = time.monotonic()

    def scan_callback(self, msg):

        front_ranges = []
        visible_ranges = []

        for i, distance in enumerate(msg.ranges):

            angle = (
                msg.angle_min
                + i * msg.angle_increment
            )

            if distance == math.inf:

                distance = msg.range_max

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min:
                continue

            if distance > msg.range_max:
                continue

            visible_ranges.append(distance)

            if abs(angle) <= math.radians(35):

                front_ranges.append(distance)

        if not front_ranges or not visible_ranges:

            self.front_distance = None
            self.visible_distance = None

            return

        self.front_distance = min(front_ranges)

        self.visible_distance = min(visible_ranges)

        self.last_scan = time.monotonic()

    def path_callback(self, msg):

        self.stop_robot()

        self.active = False
        self.path = []
        self.waypoint_index = 0

        if not msg.poses:

            self.set_status("NO_PATH")

            return

        if msg.header.frame_id != "world":

            self.set_status("INVALID_PATH")

            return

        new_path = []

        for pose in msg.poses:

            if pose.header.frame_id != "world":

                self.set_status("INVALID_PATH")

                return

            x = pose.pose.position.x
            y = pose.pose.position.y

            if not (
                math.isfinite(x)
                and math.isfinite(y)
            ):

                self.set_status("INVALID_PATH")

                return

            new_path.append((x, y))

        self.path = new_path

        self.active = True

        self.set_status("ALIGNING")

        self.get_logger().info(
            f"Received path with "
            f"{len(self.path)} waypoints"
        )

    def cancel_callback(self, msg):

        if msg.data:

            self.active = False
            self.path = []
            self.waypoint_index = 0

            self.stop_robot()

            self.set_status("CANCELLED")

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

            self.get_logger().info(
                f"Navigation status: {status}"
            )

            self.publish_status()

    def sensors_ready(self):

        if self.last_odom is None:
            return False

        if self.last_scan is None:
            return False

        now = time.monotonic()

        if now - self.last_odom > self.sensor_timeout:
            return False

        if now - self.last_scan > self.sensor_timeout:
            return False

        if self.front_distance is None:
            return False

        if self.visible_distance is None:
            return False

        return True

    def control_loop(self):

        if not self.active:

            self.stop_robot()

            return

        if not self.sensors_ready():

            self.stop_robot()

            self.set_status("SENSOR_TIMEOUT")

            return

        # Emergency world boundary check

        if abs(self.x) >= 4.70 or abs(self.y) >= 4.70:

            self.active = False

            self.stop_robot()

            self.set_status("BOUNDARY_STOP")

            return

        # Find the next waypoint

        while self.waypoint_index < len(self.path):

            wx, wy = self.path[self.waypoint_index]

            distance = math.hypot(
                wx - self.x,
                wy - self.y
            )

            final_waypoint = (
                self.waypoint_index
                == len(self.path) - 1
            )

            tolerance = (
                self.goal_tolerance
                if final_waypoint
                else self.waypoint_tolerance
            )

            if distance > tolerance:
                break

            self.waypoint_index += 1

        # Goal reached

        if self.waypoint_index >= len(self.path):

            self.active = False

            self.completed_goals += 1

            self.stop_robot()

            self.set_status("GOAL_REACHED")

            return

        # Calculate waypoint errors

        wx, wy = self.path[self.waypoint_index]

        dx = wx - self.x
        dy = wy - self.y

        distance = math.hypot(dx, dy)

        desired_heading = math.atan2(dy, dx)

        heading_error = self.normalize_angle(
            desired_heading - self.yaw
        )

        # LiDAR emergency stop

        if self.visible_distance < self.stop_distance:

            self.stop_robot()

            self.set_status("OBSTACLE_STOP")

            return

        cmd = Twist()

        # Align robot with the next waypoint

        if abs(heading_error) > self.heading_tolerance:

            cmd.linear.x = 0.0

            cmd.angular.z = self.clamp(
                self.k_angular * heading_error,
                -self.max_angular,
                self.max_angular
            )

            self.set_status("ALIGNING")

        else:

            cmd.linear.x = min(
                self.max_linear,
                self.k_linear * distance
            )

            cmd.angular.z = self.clamp(
                self.k_angular * heading_error,
                -self.max_angular,
                self.max_angular
            )

            self.set_status("FOLLOWING")

        self.cmd_pub.publish(cmd)


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = PathFollowerNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:

            if rclpy.ok():
                node.stop_robot()

            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":

    main()
