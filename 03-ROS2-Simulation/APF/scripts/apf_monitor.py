#!/usr/bin/env python3

import sys
import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry


class APFMonitor(Node):

    def __init__(self, goal_x, goal_y):

        super().__init__("apf_demo_monitor")

        self.goal_x = goal_x
        self.goal_y = goal_y
        self.odom = None

        self.subscription = self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.timer = self.create_timer(
            0.5,
            self.display
        )

    def odom_callback(self, msg):

        self.odom = msg

    def display(self):

        print("\033[2J\033[H", end="")

        print("=" * 48)
        print("          APF ROBOT LIVE MONITOR")
        print("=" * 48)

        print("\nTARGET POSITION")
        print(f"Goal X: {self.goal_x:.3f} m")
        print(f"Goal Y: {self.goal_y:.3f} m")

        if self.odom is None:

            print("\nWaiting for odometry...")
            return

        position = self.odom.pose.pose.position
        velocity = self.odom.twist.twist

        x = position.x
        y = position.y

        linear = velocity.linear.x
        angular = velocity.angular.z

        distance = math.hypot(
            self.goal_x - x,
            self.goal_y - y
        )

        print("\nCURRENT ROBOT POSITION")
        print(f"X: {x:.4f} m")
        print(f"Y: {y:.4f} m")

        print("\nCURRENT VELOCITY")
        print(f"Linear : {linear:.4f} m/s")
        print(f"Angular: {angular:.4f} rad/s")

        print("\nNAVIGATION PERFORMANCE")
        print(f"Remaining distance: {distance:.4f} m")
        print("Goal tolerance: 0.05 m")

        print("\nROBOT STATUS")

        if (
            distance <= 0.05
            and abs(linear) < 0.005
            and abs(angular) < 0.005
        ):

            print("\033[92mGOAL REACHED - ROBOT STOPPED\033[0m")

        elif distance <= 0.05:

            print("GOAL AREA REACHED - STOPPING")

        else:

            print("\033[93mNAVIGATING TO GOAL\033[0m")

        print("\n" + "=" * 48)


def main():

    goal_x = float(sys.argv[1])
    goal_y = float(sys.argv[2])

    rclpy.init(args=[])

    node = APFMonitor(goal_x, goal_y)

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
