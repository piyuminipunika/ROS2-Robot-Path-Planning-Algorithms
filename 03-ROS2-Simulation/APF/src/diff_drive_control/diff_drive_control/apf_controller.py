import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from rcl_interfaces.msg import SetParametersResult
import numpy as np
from nav_msgs.msg import Odometry
import math
import time
from tf_transformations import euler_from_quaternion
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from pathlib import Path
from datetime import datetime
from std_msgs.msg import String


class APF_controller(Node):
    def __init__(self):
        super().__init__("artificial_potential_field_controller")

        # Create publisher and subscriber
        self.publisher_ = self.create_publisher(Twist, "cmd_vel", 10)
        self.robot_pose_subscriber = self.create_subscription(
            Odometry, "/ground_truth/odom", self.robot_pose_callback, 100
        )

        self.lidar_subscriber = self.create_subscription(
            LaserScan, "lidar", self.lidar_callback, 10
        )

        self.goal = None
        self.navigation_active = False
        self.navigation_status = "IDLE"
        self.completed_goals = 0

        self.status_publisher = self.create_publisher(
            String, "/apf/status", 10
        )

        self.declare_parameter("auto_start", False)
        self.declare_parameter("cancel_navigation", False)
        self.lidar_data = None
        self.dist = []
        self.dist_t = []
        # Declare and set parameters
        self.declare_parameter("max_linear_vel", 0.2)
        self.declare_parameter("goal", [0.0, 0.0])
        self.declare_parameter("kp", 0.1)
        self.declare_parameter("eta", 0.1)
        self.declare_parameter("repulsion_radius", 0.5)
        self.kp = self.get_parameter("kp").value
        self.eta = self.get_parameter("eta").value
        self.repulsion_radius = self.get_parameter("repulsion_radius").value
        self.max_linear_vel = self.get_parameter("max_linear_vel").value
        self.goal = np.array(self.get_parameter("goal").value)
        self.navigation_active = self.get_parameter(
            "auto_start"
        ).value

        if self.navigation_active:
            self.navigation_status = "NAVIGATING"

        self.get_logger().info(
            f"APF ready. Status: {self.navigation_status}"
        )
        self.add_on_set_parameters_callback(self.parameter_callback)

        # Flag to check if robot pose is ready
        self.last_odom_time = 0.0
        self.last_lidar_time = 0.0
        self.sensor_timeout = 1.0

        # Enhanced APF configuration
        self.stuck_duration = 5.0
        self.minimum_movement = 0.05
        self.force_alpha = 0.25

        self.recovery_speed = 0.10
        self.recovery_turn_speed = 0.40
        self.recovery_timeout = 10.0
        self.max_recovery_attempts = 5

        self.reset_recovery()
        self.robot_pose_ready = False
        self.robot_orientation = 0.0
        self.robot_position = np.array([0.0, 0.0])  # Assume starting at
        self.ctrl_loop_timer = self.create_timer(
            0.1, self.control_loop
        )

        self.status_timer = self.create_timer(
            0.5, self.publish_status
        )

    def robot_pose_callback(self, msg):
        """
        Updates the robot's position and orientation based on the given message.

        Parameters:
            msg (geometry_msgs.msg.PoseStamped): The message containing the robot's pose.

        Returns:
            None
        """
        self.robot_position = np.array(
            [msg.pose.pose.position.x, msg.pose.pose.position.y]
        )

        # The pose contains the orientation in form of quaternion.
        # Convert quaternion to euler angles
        _, _, self.robot_orientation = euler_from_quaternion(
            [
                msg.pose.pose.orientation.x,
                msg.pose.pose.orientation.y,
                msg.pose.pose.orientation.z,
                msg.pose.pose.orientation.w,
            ]
        )

        self.robot_pose_ready = True
        self.last_odom_time = time.monotonic()

    def lidar_callback(self, msg):
        self.lidar_data = msg
        self.last_lidar_time = time.monotonic()

    def attractive_potential(self):
        if self.goal is None:
            return np.array([0.0, 0.0])

        # The attractive potential is the proportional distance towards the goal
        return self.kp * (self.goal - self.robot_position)

    def repulsive_potential(self):

        if self.lidar_data is None:
            return np.zeros(2)

        scan = self.lidar_data

        force = np.zeros(2)
        count = 0

        for i, distance in enumerate(scan.ranges):

            if not math.isfinite(distance):
                continue

            if distance < max(scan.range_min, 0.01):
                continue

            if distance > scan.range_max:
                continue

            if distance >= self.repulsion_radius:
                continue

            local_angle = (
                scan.angle_min
                + i * scan.angle_increment
            )

            world_angle = (
                local_angle
                + self.robot_orientation
            )

            away_direction = np.array([
                -math.cos(world_angle),
                -math.sin(world_angle)
            ])

            magnitude = (
                self.eta
                * (1.0 / distance
                   - 1.0 / self.repulsion_radius)
                / (distance ** 2)
            )

            force += magnitude * away_direction
            count += 1

        if count > 0:
            force /= count

        return force

    def get_dist_from_obstacles(self):

        if self.lidar_data is None:
            return 0.0

        scan = self.lidar_data

        valid = [
            d for d in scan.ranges
            if math.isfinite(d)
            and scan.range_min <= d <= scan.range_max
            and d > 0.0
        ]

        return min(valid) if valid else scan.range_max

    def get_front_distance(self):

        if self.lidar_data is None:
            return 0.0

        scan = self.lidar_data
        distances = []

        for i, distance in enumerate(scan.ranges):

            angle = (
                scan.angle_min
                + i * scan.angle_increment
            )

            if abs(angle) <= math.radians(35):

                if (
                    math.isfinite(distance)
                    and scan.range_min <= distance <= scan.range_max
                ):
                    distances.append(distance)

        return min(distances) if distances else scan.range_max

    def reset_recovery(self):

        self.filtered_force = None
        self.previous_angular = 0.0
        self.turning = True

        self.progress_position = None
        self.progress_time = time.monotonic()

        self.recovery_mode = None
        self.recovery_direction = 1.0
        self.recovery_start = 0.0
        self.recovery_position = None
        self.recovery_attempts = 0
        self.recovery_heading = 0.0

    def normalize_angle(self, angle):

        return math.atan2(
            math.sin(angle),
            math.cos(angle)
        )

    def sector_clearance(self, lower, upper):

        scan = self.lidar_data
        distances = []

        for i, distance in enumerate(scan.ranges):

            angle = math.degrees(
                scan.angle_min
                + i * scan.angle_increment
            )

            if lower <= angle <= upper:

                if math.isinf(distance) and distance > 0:
                    distances.append(scan.range_max)

                elif (
                    math.isfinite(distance)
                    and scan.range_min <= distance <= scan.range_max
                ):
                    distances.append(distance)

        if not distances:
            return 0.0

        return float(np.percentile(distances, 25))

    def start_recovery(self, now):

        if self.recovery_attempts >= self.max_recovery_attempts:

            self.navigation_active = False
            self.navigation_status = "STUCK"
            self.publisher_.publish(Twist())

            self.get_logger().warn(
                "Recovery attempts exhausted. Robot stopped."
            )

            return

        left = self.sector_clearance(20, 75)
        right = self.sector_clearance(-75, -20)

        if self.recovery_attempts == 0:

            self.recovery_direction = (
                1.0 if left >= right else -1.0
            )

        else:

            # Try the opposite direction
            # if the previous attempt failed.
            self.recovery_direction *= -1.0

        self.recovery_attempts += 1
        self.recovery_mode = "TURN"
        self.recovery_start = now

        self.recovery_heading = self.normalize_angle(
            self.robot_orientation
            + self.recovery_direction * math.radians(60)
        )

        self.recovery_position = self.robot_position.copy()

        self.navigation_status = "RECOVERY_TURN"

        self.get_logger().warn(
            f"Recovery attempt {self.recovery_attempts}"
        )

    def finish_recovery(self, now):

        self.recovery_mode = None
        self.filtered_force = None
        self.previous_angular = 0.0
        self.turning = True

        self.progress_position = self.robot_position.copy()
        self.progress_time = now

        self.navigation_status = "NAVIGATING"

        self.publisher_.publish(Twist())

        self.get_logger().info(
            "Recovery finished. Resuming APF."
        )

    def recovery_step(self, now):

        velocity = Twist()

        if now - self.recovery_start > self.recovery_timeout:

            self.publisher_.publish(Twist())
            self.start_recovery(now)
            return

        if self.recovery_mode == "TURN":

            self.navigation_status = "RECOVERY_TURN"

            error = self.normalize_angle(
                self.recovery_heading
                - self.robot_orientation
            )

            if abs(error) < 0.12:

                if self.get_front_distance() > 0.45:

                    self.recovery_mode = "MOVE"
                    self.recovery_position = (
                        self.robot_position.copy()
                    )

                else:

                    self.recovery_heading = self.normalize_angle(
                        self.recovery_heading
                        + self.recovery_direction
                        * math.radians(30)
                    )

            else:

                velocity.angular.z = (
                    self.recovery_direction
                    * min(
                        self.recovery_turn_speed,
                        max(0.12, abs(error))
                    )
                )

        elif self.recovery_mode == "MOVE":

            self.navigation_status = "RECOVERY_MOVE"

            moved = np.linalg.norm(
                self.robot_position
                - self.recovery_position
            )

            if moved >= 0.40:

                self.finish_recovery(now)
                return

            if self.get_front_distance() <= 0.35:

                self.publisher_.publish(Twist())
                self.start_recovery(now)
                return

            velocity.linear.x = self.recovery_speed

            error = self.normalize_angle(
                self.recovery_heading
                - self.robot_orientation
            )

            velocity.angular.z = max(
                -0.25, min(error, 0.25)
            )

        self.publisher_.publish(velocity)

    def control_loop(self):

        if not self.navigation_active:
            return

        if (
            self.goal is None
            or not self.robot_pose_ready
            or self.lidar_data is None
        ):
            self.publisher_.publish(Twist())
            return

        now = time.monotonic()

        if (
            now - self.last_odom_time > self.sensor_timeout
            or now - self.last_lidar_time > self.sensor_timeout
        ):
            self.publisher_.publish(Twist())
            self.navigation_status = "WAITING_FOR_SENSORS"
            self.recovery_mode = None
            self.filtered_force = None
            self.previous_angular = 0.0
            self.progress_position = None
            self.progress_time = now
            return

        target_distance = float(np.linalg.norm(
            self.goal - self.robot_position
        ))

        # Record obstacle distance in all modes
        self.dist.append(self.get_dist_from_obstacles())

        # Check goal before recovery
        if target_distance <= 0.05:

            self.publisher_.publish(Twist())
            self.navigation_active = False
            self.navigation_status = "GOAL_REACHED"
            self.completed_goals += 1

            self.reset_recovery()

            self.get_logger().info(
                f"Goal {self.completed_goals} reached successfully!"
            )

            self.publish_status()
            self.save_performance_graph()
            return

        # Simulation boundary protection
        if np.any(np.abs(self.robot_position) >= 4.70):

            self.publisher_.publish(Twist())
            self.navigation_active = False
            self.navigation_status = "BOUNDARY_STOP"
            return

        if self.recovery_mode is not None:

            self.recovery_step(now)
            return

        self.navigation_status = "NAVIGATING"

        if self.progress_position is None:

            self.progress_position = self.robot_position.copy()
            self.progress_time = now

        elif now - self.progress_time >= self.stuck_duration:

            movement = np.linalg.norm(
                self.robot_position - self.progress_position
            )

            if movement < self.minimum_movement:

                self.publisher_.publish(Twist())
                self.start_recovery(now)
                return

            self.progress_position = self.robot_position.copy()
            self.progress_time = now

        # Calculate the resultant force
        attractive = self.attractive_potential()
        repulsive = self.repulsive_potential()
        raw_force = attractive + repulsive

        if self.filtered_force is None:

            self.filtered_force = raw_force.copy()

        else:

            self.filtered_force = (
                self.force_alpha * raw_force
                + (1.0 - self.force_alpha)
                * self.filtered_force
            )

        resultant_force = self.filtered_force


        # Calculate the velocity command
        angular_direction = math.atan2(resultant_force[1], resultant_force[0])
        angular_error = angular_direction - self.robot_orientation

        angular_error = math.atan2(
            math.sin(angular_error),
            math.cos(angular_error)
        )
        linear_error = math.sqrt(
            resultant_force[0] * resultant_force[0]
            + resultant_force[1] * resultant_force[1]
        )
        target_dist = math.sqrt(
            (self.goal[0] - self.robot_position[0]) ** 2
            + (self.goal[1] - self.robot_position[1]) ** 2
        )

        velocity = Twist()

        # Turning hysteresis
        if self.turning:

            if abs(angular_error) < 0.15:
                self.turning = False

        elif abs(angular_error) > 0.35:

            self.turning = True

        if not self.turning:

            velocity.linear.x = min(
                linear_error * self.max_linear_vel,
                0.15,
                0.5 * target_dist
            )

            velocity.linear.x *= max(
                0.0, math.cos(angular_error)
            )

        desired_angular = max(
            -0.5, min(angular_error, 0.5)
        )

        velocity.angular.z = (
            0.35 * desired_angular
            + 0.65 * self.previous_angular
        )

        self.previous_angular = velocity.angular.z

        # Forward obstacle protection
        front_distance = self.get_front_distance()

        if front_distance < 0.45:

            scale = max(
                0.0,
                min(1.0, (front_distance - 0.25) / 0.20)
            )

            velocity.linear.x *= scale

        if front_distance <= 0.25:

            velocity.linear.x = 0.0

        self.publisher_.publish(velocity)

    def publish_status(self):

        msg = String()
        msg.data = (
            f"{self.navigation_status}|"
            f"{self.completed_goals}"
        )

        self.status_publisher.publish(msg)

    def save_performance_graph(self):

        try:
            output_dir = (
                Path.home()
                / ".local/share/robopath"
                / "apf_results"
            )

            output_dir.mkdir(
                parents=True, exist_ok=True
            )

            timestamp = datetime.now().strftime(
                "%Y%m%d_%H%M%S_%f"
            )

            filename = output_dir / (
                f"goal_{self.completed_goals}_{timestamp}.png"
            )

            fig, ax = plt.subplots(figsize=(9, 5))

            ax.plot(
                self.dist,
                color="red",
                linewidth=2.0
            )

            ax.set_title(
                f"Goal {self.completed_goals}: "
                "Distance from Obstacles"
            )

            ax.set_xlabel("Sample Index")
            ax.set_ylabel("Distance (m)")
            ax.grid(True)

            fig.tight_layout()
            fig.savefig(filename, dpi=150)
            plt.close(fig)

            self.get_logger().info(
                f"Performance graph saved: {filename}"
            )

        except Exception as exc:
            self.get_logger().error(
                f"Graph saving failed: {exc}"
            )

    def parameter_callback(self, params):

        for param in params:
            if param.name == "goal":
                try:
                    goal = np.asarray(
                        param.value, dtype=float
                    )

                    if (
                        goal.shape != (2,)
                        or not np.all(np.isfinite(goal))
                    ):
                        raise ValueError("Invalid goal")

                except (ValueError, TypeError):
                    return SetParametersResult(
                        successful=False,
                        reason="Goal must contain two finite coordinates"
                    )

        for param in params:
            if param.name == "kp":
                self.kp = param.value
            elif param.name == "eta":
                self.eta = param.value
            elif param.name == "repulsion_radius":
                self.repulsion_radius = param.value
            elif param.name == "max_linear_vel":
                self.max_linear_vel = param.value
            elif param.name == "goal":

                self.publisher_.publish(Twist())

                self.goal = np.array(
                    param.value, dtype=float
                )

                self.dist = []
                self.dist_t = []

                self.reset_recovery()

                self.navigation_active = True
                self.navigation_status = "NAVIGATING"

                self.get_logger().info(
                    f"New goal received: {self.goal}"
                )

            elif param.name == "cancel_navigation":

                if param.value:

                    self.navigation_active = False
                    self.navigation_status = "CANCELLED"
                    self.reset_recovery()

                    self.publisher_.publish(Twist())

                    self.get_logger().info(
                        "Navigation cancelled."
                    )

        self.get_logger().info(
            f"kp: {self.kp}, eta: {self.eta}, repulsion_radius: {self.repulsion_radius}, max_linear_vel: {self.max_linear_vel}, goal: {self.goal}"
        )

        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    controller = APF_controller()
    rclpy.spin(controller)
    controller.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
