#!/usr/bin/env python3
"""Standalone A* planner test."""

import sys
from pathlib import Path

workspace = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(workspace / "src" / "robopath_astar")
)

from robopath_astar.occupancy_grid import OccupancyGrid
from robopath_astar.astar_algorithm import AStarPlanner


world_file = (
    workspace
    / "src"
    / "diff_drive_description"
    / "worlds"
    / "my_world.sdf"
)

grid = OccupancyGrid(world_file)

planner = AStarPlanner(grid)

test_cases = [
    ("Test 1 - Simple goal", (0, 0), (1, 1)),
    ("Test 2 - Around obstacle", (0, 0), (4, 0)),
    ("Test 3 - Upper left", (0, 0), (-3.5, 3.5)),
    ("Test 4 - Lower right", (0, 0), (4, -4)),
    ("Test 5 - Occupied goal", (0, 0), (2, 0)),
    ("Test 6 - Same position", (0, 0), (0, 0))
]

for name, start_world, goal_world in test_cases:

    print("\n" + "=" * 50)
    print(name)
    print("=" * 50)

    start = grid.world_to_grid(*start_world)
    goal = grid.world_to_grid(*goal_world)

    print(f"Start world: {start_world}")
    print(f"Goal world: {goal_world}")
    print(f"Start cell: {start}")
    print(f"Goal cell: {goal}")

    path = planner.plan(start, goal)

    planner.print_statistics(path)

    if path is not None:

        assert path[0] == start
        assert path[-1] == goal

        assert all(
            grid.is_free(*cell)
            for cell in path
        )

        for current, following in zip(
            path, path[1:]
        ):

            valid_neighbors = dict(
                planner.get_neighbors(current)
            )

            assert following in valid_neighbors

        print("Path validation: PASSED")

        world_path = planner.path_to_world(path)

        print(f"First waypoint: {world_path[0]}")
        print(f"Last waypoint: {world_path[-1]}")

    else:

        print("No valid path returned")

    expected = (
        "INVALID_GOAL"
        if name.startswith("Test 5")
        else "PATH_FOUND"
    )

    assert planner.status == expected

print("\nAll A* test cases passed.")
