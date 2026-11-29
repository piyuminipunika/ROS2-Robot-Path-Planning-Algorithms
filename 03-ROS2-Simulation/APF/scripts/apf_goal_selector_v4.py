#!/usr/bin/env python3

import math
import time
import subprocess
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.widgets import Button


# ==========================================
# Configuration
# ==========================================

WORLD_FILE = (
    Path(__file__).resolve().parents[1]
    / "src/diff_drive_description/worlds/my_world.sdf"
)

SAFETY_MARGIN = 0.25
WALL_MARGIN = 0.40

START_X = 0.0
START_Y = 0.0

selected_goal = None
confirmed = False

obstacles = []
walls = []

COLORS = {
    "box_obstacle1": "red",
    "box_obstacle2": "royalblue",
    "tall_box": "green",
    "box_obstacle4": "gold",
    "box_obstacle5": "purple"
}


# ==========================================
# Read Gazebo world
# ==========================================

root = ET.parse(WORLD_FILE).getroot()

for model in root.findall(".//world/model"):

    name = model.get("name", "")

    pose = list(map(float, model.findtext(
        "pose", "0 0 0 0 0 0"
    ).split()))

    size_element = model.find(
        ".//collision/geometry/box/size"
    )

    if size_element is None:
        continue

    size = list(map(float, size_element.text.split()))

    x, y = pose[0], pose[1]
    width, height = size[0], size[1]

    item = (name, x, y, width, height)

    if "wall" in name.lower():
        walls.append(item)

    elif "ground" not in name.lower():
        obstacles.append(item)


if len(walls) < 4:
    sys.exit("ERROR: Could not identify boundary walls.")


# ==========================================
# Calculate valid boundary limits
# ==========================================

vertical_walls = [
    w for w in walls if w[4] > w[3]
]

horizontal_walls = [
    w for w in walls if w[3] > w[4]
]

left = min(vertical_walls, key=lambda w: w[1])
right = max(vertical_walls, key=lambda w: w[1])

bottom = min(horizontal_walls, key=lambda w: w[2])
top = max(horizontal_walls, key=lambda w: w[2])

X_MIN = left[1] + left[3] / 2 + WALL_MARGIN
X_MAX = right[1] - right[3] / 2 - WALL_MARGIN

Y_MIN = bottom[2] + bottom[4] / 2 + WALL_MARGIN
Y_MAX = top[2] - top[4] / 2 - WALL_MARGIN


# ==========================================
# Goal validation
# ==========================================

def validate_goal(x, y):

    if not (X_MIN <= x <= X_MAX and
            Y_MIN <= y <= Y_MAX):

        return False, "Too close to boundary walls!"

    for name, ox, oy, w, h in obstacles:

        if (
            abs(x - ox) <= w / 2 + SAFETY_MARGIN
            and
            abs(y - oy) <= h / 2 + SAFETY_MARGIN
        ):

            return False, f"Too close to {name}!"

    return True, "Valid goal. Click Send Goal."


# ==========================================
# Create interactive map
# ==========================================

fig, ax = plt.subplots(figsize=(10, 9))

fig.canvas.manager.set_window_title(
    "APF V4 - Multi-Goal Navigation"
)

plt.subplots_adjust(bottom=0.30, top=0.88)

ax.set_title(
    "APF Robot Navigation\n"
    "Click on a free location to select a goal",
    fontsize=15,
    fontweight="bold"
)

ax.set_xlabel("X Position (m)")
ax.set_ylabel("Y Position (m)")

ax.set_aspect("equal")

ax.set_xlim(left[1] - 0.5, right[1] + 0.5)
ax.set_ylim(bottom[2] - 0.5, top[2] + 0.5)

ax.set_facecolor("#ffe4e4")

ax.grid(True, linestyle="--", alpha=0.4)

# Valid navigation area

ax.add_patch(Rectangle(
    (X_MIN, Y_MIN),
    X_MAX - X_MIN,
    Y_MAX - Y_MIN,
    facecolor="white",
    edgecolor="green",
    linestyle="--",
    linewidth=2,
    zorder=0
))


# ==========================================
# Draw boundary walls
# ==========================================

for name, x, y, w, h in walls:

    ax.add_patch(Rectangle(
        (x - w / 2, y - h / 2),
        w,
        h,
        facecolor="dimgray",
        edgecolor="black",
        zorder=3
    ))


# ==========================================
# Draw obstacles and safety zones
# ==========================================

for name, x, y, w, h in obstacles:

    ax.add_patch(Rectangle(
        (
            x - w / 2 - SAFETY_MARGIN,
            y - h / 2 - SAFETY_MARGIN
        ),
        w + 2 * SAFETY_MARGIN,
        h + 2 * SAFETY_MARGIN,
        facecolor="lightcoral",
        edgecolor="red",
        alpha=0.35,
        linestyle="--",
        zorder=1
    ))

    ax.add_patch(Rectangle(
        (x - w / 2, y - h / 2),
        w,
        h,
        facecolor=COLORS.get(name, "orange"),
        edgecolor="black",
        linewidth=1.5,
        zorder=3
    ))

    ax.text(
        x,
        y,
        f"({x:g}, {y:g})",
        ha="center",
        va="center",
        fontsize=9,
        color="black",
        bbox=dict(
            facecolor="white",
            alpha=0.8,
            edgecolor="none"
        ),
        zorder=4
    )


# ==========================================
# Robot start position
# ==========================================

ax.plot(
    START_X,
    START_Y,
    "bo",
    markersize=12,
    label="Robot Position",
    zorder=5
)

ax.annotate(
    "START (0, 0)",
    (START_X, START_Y),
    xytext=(10, 10),
    textcoords="offset points"
)


# ==========================================
# Selected goal marker
# ==========================================

goal_marker, = ax.plot(
    [],
    [],
    marker="*",
    color="green",
    markersize=20,
    linestyle="None",
    label="Selected Goal",
    zorder=6
)

ax.legend(loc="upper right")

status = fig.text(
    0.5,
    0.23,
    "Select a goal by clicking on the map.",
    ha="center",
    fontsize=12,
    color="navy"
)

coordinates = fig.text(
    0.5,
    0.19,
    "Goal X: --    Goal Y: --",
    ha="center",
    fontsize=12,
    fontweight="bold"
)


# ==========================================
# Mouse click event
# ==========================================

def on_click(event):

    global selected_goal

    if event.inaxes != ax or event.button != 1:
        return

    if event.xdata is None or event.ydata is None:
        return

    x = round(event.xdata, 2)
    y = round(event.ydata, 2)

    valid, message = validate_goal(x, y)

    coordinates.set_text(
        f"Goal X: {x:.2f} m    Goal Y: {y:.2f} m"
    )

    goal_marker.set_data([x], [y])

    if valid:

        selected_goal = (x, y)

        goal_marker.set_color("green")
        status.set_color("green")
        status.set_text(message)

    else:

        selected_goal = None

        goal_marker.set_color("red")
        status.set_color("red")
        status.set_text(message)

    fig.canvas.draw_idle()


# ==========================================
# Confirm button
# ==========================================


# ==========================================
# ROS 2 Communication
# ==========================================

class NavigationGUI(Node):

    def __init__(self):

        super().__init__("apf_navigation_gui")

        self.odom = None
        self.last_odom = 0.0
        self.last_status = 0.0
        self.nav_status = "WAITING"
        self.completed = 0
        self.active_goal = None
        self.pending = None

        self.create_subscription(
            Odometry,
            "/ground_truth/odom",
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            String,
            "/apf/status",
            self.status_callback,
            10
        )

        self.client = self.create_client(
            SetParameters,
            "/apf_controller/set_parameters"
        )

    def odom_callback(self, msg):

        self.odom = msg
        self.last_odom = time.monotonic()

    def status_callback(self, msg):

        parts = msg.data.split("|")

        if len(parts) == 2:
            try:
                self.nav_status = parts[0]
                self.completed = int(parts[1])
                self.last_status = time.monotonic()
            except ValueError:
                pass

    def send_parameter(self, parameter, goal=None):

        if self.pending is not None:
            show_message("Previous request is pending.", "red")
            return

        if not self.client.service_is_ready():
            show_message("APF controller is not ready!", "red")
            return

        request = SetParameters.Request()

        request.parameters = [
            parameter.to_parameter_msg()
        ]

        self.pending = self.client.call_async(request)

        def finished(future):

            self.pending = None

            try:
                response = future.result()

                if all(r.successful for r in response.results):

                    if goal is not None:

                        self.active_goal = goal

                        active_marker.set_data(
                            [goal[0]], [goal[1]]
                        )

                        show_message("Goal sent successfully!", "green")

                    else:

                        show_message("Cancel request accepted.", "orange")

                else:
                    show_message("Controller rejected request.", "red")

            except Exception as exc:

                show_message(str(exc), "red")

        self.pending.add_done_callback(finished)


rclpy.init(args=[])
node = NavigationGUI()

# ==========================================
# Live Robot Position and Trajectory
# ==========================================

robot_marker, = ax.plot(
    [], [],
    "bo",
    markersize=11,
    zorder=8
)

active_marker, = ax.plot(
    [], [],
    marker="x",
    color="darkgreen",
    markersize=12,
    linestyle="None",
    label="Active Goal",
    zorder=7
)

path_line, = ax.plot(
    [], [],
    color="royalblue",
    linewidth=1.8,
    alpha=0.8,
    label="Robot Trajectory",
    zorder=5
)

ax.legend(loc="upper right")

path_x = []
path_y = []

navigation_info = fig.text(
    0.5, 0.145,
    "Waiting for robot data...",
    ha="center",
    fontsize=11
)

performance_info = fig.text(
    0.5, 0.105,
    "Completed Goals: 0",
    ha="center",
    fontsize=11,
    fontweight="bold"
)


def show_message(message, color):

    status.set_text(message)
    status.set_color(color)
    fig.canvas.draw_idle()


# ==========================================
# Send Goal
# ==========================================

def send_goal(event):

    if selected_goal is None:

        show_message(
            "Please select a valid goal!",
            "red"
        )
        return

    x, y = selected_goal

    parameter = Parameter(
        "goal",
        Parameter.Type.DOUBLE_ARRAY,
        [float(x), float(y)]
    )

    node.send_parameter(
        parameter,
        goal=(x, y)
    )


# ==========================================
# Cancel Navigation
# ==========================================

def cancel_goal(event):

    parameter = Parameter(
        "cancel_navigation",
        Parameter.Type.BOOL,
        True
    )

    node.send_parameter(parameter)


# ==========================================
# Reset Selection
# ==========================================

def reset_goal(event):

    global selected_goal

    selected_goal = None

    goal_marker.set_data([], [])

    coordinates.set_text(
        "Goal X: --    Goal Y: --"
    )

    show_message(
        "Select another goal on the map.",
        "navy"
    )


# ==========================================
# Open Performance Graphs
# ==========================================

def show_graphs(event):

    folder = Path.home() / ".local/share/robopath/apf_results"

    folder.mkdir(
        parents=True,
        exist_ok=True
    )

    subprocess.Popen(
        ["xdg-open", str(folder)]
    )


# ==========================================
# Update Live Display
# ==========================================

def update_display():

    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.0)

    now = time.monotonic()

    if node.odom is not None and now - node.last_odom < 3.0:

        position = node.odom.pose.pose.position
        velocity = node.odom.twist.twist

        x = position.x
        y = position.y

        robot_marker.set_data([x], [y])

        if not path_x or math.hypot(
            x - path_x[-1],
            y - path_y[-1]
        ) > 0.02:

            path_x.append(x)
            path_y.append(y)

        path_line.set_data(path_x, path_y)

        remaining = "--"

        if node.active_goal is not None:

            distance = math.hypot(
                node.active_goal[0] - x,
                node.active_goal[1] - y
            )

            remaining = f"{distance:.3f} m"

        navigation_info.set_text(
            f"Robot: ({x:.2f}, {y:.2f}) | "
            f"Speed: {velocity.linear.x:.2f} m/s | "
            f"Remaining: {remaining}"
        )

    else:

        navigation_info.set_text(
            "Waiting for fresh odometry data..."
        )

    current_status = node.nav_status

    if now - node.last_status > 3.0:
        current_status = "WAITING FOR CONTROLLER"

    performance_info.set_text(
        f"Status: {current_status}  |  "
        f"Completed Goals: {node.completed}"
    )

    fig.canvas.draw_idle()


# ==========================================
# GUI Buttons
# ==========================================

send_ax = plt.axes([0.06, 0.025, 0.20, 0.055])
cancel_ax = plt.axes([0.29, 0.025, 0.20, 0.055])
reset_ax = plt.axes([0.52, 0.025, 0.17, 0.055])
graph_ax = plt.axes([0.72, 0.025, 0.22, 0.055])

send_button = Button(
    send_ax,
    "Send Goal",
    color="lightgreen",
    hovercolor="limegreen"
)

cancel_button = Button(
    cancel_ax,
    "Cancel Goal",
    color="lightcoral"
)

reset_button = Button(
    reset_ax,
    "Reset",
    color="lightgray"
)

graph_button = Button(
    graph_ax,
    "Show Graphs",
    color="lightblue"
)

send_button.on_clicked(send_goal)
cancel_button.on_clicked(cancel_goal)
reset_button.on_clicked(reset_goal)
graph_button.on_clicked(show_graphs)

fig.canvas.mpl_connect(
    "button_press_event",
    on_click
)

timer = fig.canvas.new_timer(interval=100)
timer.add_callback(update_display)
timer.start()

try:
    plt.show()

finally:

    timer.stop()
    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
