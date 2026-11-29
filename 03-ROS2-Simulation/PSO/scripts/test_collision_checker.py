"""Standalone collision checker tests."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(ROOT / "src" / "robopath_pso"),
)

from robopath_pso.occupancy_grid import OccupancyGrid
from robopath_pso.collision_checker import CollisionChecker


world_file = (
    ROOT
    / "src"
    / "diff_drive_description"
    / "worlds"
    / "my_world.sdf"
)

grid = OccupancyGrid(
    world_file,
    resolution=0.1,
    inflation_radius=0.25,
)

checker = CollisionChecker(grid)

print("\n========== COLLISION TESTS ==========\n")

# Test 1: Free position.
assert checker.is_point_free((0.0, 0.0))

print("[PASS] Free position")

# Test 2: Obstacle position.
assert not checker.is_point_free((2.0, 0.0))

print("[PASS] Obstacle position")

# Test 3: Outside map.
assert not checker.is_point_free((6.0, 0.0))

print("[PASS] Map boundary")

# Test 4: Free line segment.
assert checker.is_segment_free(
    (0.0, 0.0),
    (1.0, 0.0),
)

print("[PASS] Free line segment")

# Test 5: Segment crossing an obstacle.
assert not checker.is_segment_free(
    (0.0, 0.0),
    (4.0, 0.0),
)

print("[PASS] Obstacle intersection")

# Test 6: Inflated obstacle region.
assert not checker.is_point_free(
    (1.3, 0.0)
)

print("[PASS] Obstacle inflation")

# Test 7: Safe alternative path.
safe_path = np.array([
    [0.0, 0.0],
    [1.0, -1.0],
    [3.0, -1.0],
    [4.0, 0.0],
])

assert checker.is_path_free(safe_path)

print("[PASS] Safe alternative path")

# Test 8: Unsafe path.
unsafe_path = np.array([
    [0.0, 0.0],
    [2.0, 0.0],
    [4.0, 0.0],
])

assert not checker.is_path_free(unsafe_path)

print("[PASS] Unsafe path rejection")

# Test 9: Zero-length segment.
assert checker.is_segment_free(
    (0.0, 0.0),
    (0.0, 0.0),
)

print("[PASS] Zero-length segment")

# Test 10: Boundary wall.
assert not checker.is_segment_free(
    (4.0, 0.0),
    (4.95, 0.0),
)

print("[PASS] Boundary wall detection")

print("\n========== COLLISION COUNTS ==========")

print(
    "Direct path:",
    checker.path_collision_count([
        [0.0, 0.0],
        [4.0, 0.0],
    ]),
)

print(
    "Safe alternative:",
    checker.path_collision_count(safe_path),
)

print(
    "Unsafe path:",
    checker.path_collision_count(unsafe_path),
)

print("\n====================================")
print("ALL COLLISION TESTS PASSED")
print("====================================")
