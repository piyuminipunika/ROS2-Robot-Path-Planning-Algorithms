#!/usr/bin/env python3
"""8-connected A* path planning for RoboPath Lab."""

import heapq
import math
import time


class AStarPlanner:

    def __init__(self, occupancy_grid):

        self.grid = occupancy_grid
        self.resolution = occupancy_grid.resolution

        self.movements = [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
            (-1, -1),
            (-1, 1),
            (1, -1),
            (1, 1)
        ]

        self.expanded_nodes = set()
        self.planning_time = 0.0
        self.path_cost = 0.0
        self.status = "IDLE"

    def heuristic(self, current, goal):
        """Calculate Octile distance."""

        dx = abs(current[1] - goal[1])
        dy = abs(current[0] - goal[0])

        D = self.resolution
        D2 = math.sqrt(2) * D

        return (
            D * (dx + dy)
            + (D2 - 2 * D) * min(dx, dy)
        )

    def get_neighbors(self, current):
        """Generate valid neighboring cells."""

        row, col = current

        for dr, dc in self.movements:

            new_row = row + dr
            new_col = col + dc

            if not self.grid.is_free(
                new_row, new_col
            ):
                continue

            # Prevent diagonal corner cutting.
            if dr != 0 and dc != 0:

                if not self.grid.is_free(
                    row + dr, col
                ):
                    continue

                if not self.grid.is_free(
                    row, col + dc
                ):
                    continue

            movement_cost = (
                math.hypot(dr, dc)
                * self.resolution
            )

            yield (
                (new_row, new_col),
                movement_cost
            )

    def reconstruct_path(self, came_from, current):
        """Reconstruct path from goal to start."""

        path = [current]

        while current in came_from:

            current = came_from[current]
            path.append(current)

        path.reverse()

        return path

    def plan(self, start, goal):
        """Find a path between two grid cells."""

        start_time = time.perf_counter()

        self.expanded_nodes.clear()
        self.path_cost = 0.0
        self.planning_time = 0.0
        self.status = "PLANNING"

        if not self.grid.is_free(*start):

            self.status = "INVALID_START"
            self.planning_time = (
                time.perf_counter() - start_time
            )

            return None

        if not self.grid.is_free(*goal):

            self.status = "INVALID_GOAL"
            self.planning_time = (
                time.perf_counter() - start_time
            )

            return None

        open_set = []

        came_from = {}

        g_score = {
            start: 0.0
        }

        h_start = self.heuristic(start, goal)

        heapq.heappush(
            open_set,
            (h_start, h_start, 0.0, start)
        )

        while open_set:

            _, _, current_g, current = (
                heapq.heappop(open_set)
            )

            if current_g > g_score.get(
                current, math.inf
            ):
                continue

            if current in self.expanded_nodes:
                continue

            self.expanded_nodes.add(current)

            if current == goal:

                path = self.reconstruct_path(
                    came_from, current
                )

                self.path_cost = g_score[current]

                self.planning_time = (
                    time.perf_counter() - start_time
                )

                self.status = "PATH_FOUND"

                return path

            for neighbor, movement_cost in (
                self.get_neighbors(current)
            ):

                if neighbor in self.expanded_nodes:
                    continue

                tentative_g = (
                    g_score[current]
                    + movement_cost
                )

                if tentative_g < g_score.get(
                    neighbor, math.inf
                ):

                    came_from[neighbor] = current

                    g_score[neighbor] = tentative_g

                    h = self.heuristic(
                        neighbor, goal
                    )

                    f = tentative_g + h

                    heapq.heappush(
                        open_set,
                        (
                            f,
                            h,
                            tentative_g,
                            neighbor
                        )
                    )

        self.planning_time = (
            time.perf_counter() - start_time
        )

        self.status = "NO_PATH"

        return None

    def path_to_world(self, path):
        """Convert grid path into world coordinates."""

        if path is None:
            return []

        return [
            self.grid.grid_to_world(row, col)
            for row, col in path
        ]

    def print_statistics(self, path):

        print("\n========== A* STATISTICS ==========")

        print(f"Status: {self.status}")

        print(
            f"Planning time: "
            f"{self.planning_time * 1000:.3f} ms"
        )

        print(
            f"Expanded nodes: "
            f"{len(self.expanded_nodes)}"
        )

        print(
            f"Path cells: "
            f"{len(path) if path else 0}"
        )

        print(
            f"Path length: "
            f"{self.path_cost:.3f} m"
        )

        print("===================================")
