"""Conservative collision checking for PSO paths."""

import numpy as np


class CollisionChecker:

    def __init__(self, grid):

        self.grid = grid
        self.resolution = float(grid.resolution)

        self.x_min = -5.0
        self.y_min = -5.0

        self.height, self.width = grid.inflated_grid.shape

        self.x_max = (
            self.x_min + self.width * self.resolution
        )

        self.y_max = (
            self.y_min + self.height * self.resolution
        )

        # Precompute occupied-cell bounding boxes.
        rows, cols = np.nonzero(
            grid.inflated_grid != 0
        )

        self.cell_min = np.column_stack((
            self.x_min + cols * self.resolution,
            self.y_min + rows * self.resolution,
        ))

        self.cell_max = (
            self.cell_min + self.resolution
        )

    def in_bounds(self, point):

        point = np.asarray(point, dtype=float)

        if point.shape != (2,):
            return False

        if not np.isfinite(point).all():
            return False

        x, y = point

        return (
            self.x_min <= x < self.x_max
            and self.y_min <= y < self.y_max
        )

    def segment_collision_count(self, start, end):

        start = np.asarray(start, dtype=float)
        end = np.asarray(end, dtype=float)

        if not self.in_bounds(start):
            return 1

        if not self.in_bounds(end):
            return 1

        direction = end - start

        count = len(self.cell_min)

        t_enter = np.zeros(count)
        t_exit = np.ones(count)

        valid = np.ones(count, dtype=bool)

        eps = 1e-10

        # Segment versus axis-aligned cell boxes.
        for axis in range(2):

            low = self.cell_min[:, axis] - eps
            high = self.cell_max[:, axis] + eps

            if abs(direction[axis]) < eps:

                valid &= (
                    (start[axis] >= low)
                    & (start[axis] <= high)
                )

            else:

                t1 = (
                    low - start[axis]
                ) / direction[axis]

                t2 = (
                    high - start[axis]
                ) / direction[axis]

                t_enter = np.maximum(
                    t_enter,
                    np.minimum(t1, t2),
                )

                t_exit = np.minimum(
                    t_exit,
                    np.maximum(t1, t2),
                )

        intersections = valid & (
            t_enter <= t_exit
        )

        return int(np.count_nonzero(intersections))

    def is_point_free(self, point):

        return (
            self.in_bounds(point)
            and self.segment_collision_count(
                point, point
            ) == 0
        )

    def is_segment_free(self, start, end):

        return (
            self.segment_collision_count(
                start, end
            ) == 0
        )

    def path_collision_count(self, path):

        path = np.asarray(path, dtype=float)

        if (
            path.ndim != 2
            or path.shape[1] != 2
            or len(path) < 1
        ):
            raise ValueError("Invalid path shape")

        if not np.isfinite(path).all():
            raise ValueError("Path must be finite")

        if len(path) == 1:

            return self.segment_collision_count(
                path[0], path[0]
            )

        total = 0

        for i in range(len(path) - 1):

            total += self.segment_collision_count(
                path[i],
                path[i + 1],
            )

        return total

    def is_path_free(self, path):

        return self.path_collision_count(path) == 0
