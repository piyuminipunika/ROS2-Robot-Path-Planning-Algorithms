"""First standalone PSO planning experiment."""

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

sys.path.insert(
    0,
    str(ROOT / "src" / "robopath_pso"),
)

from robopath_pso.occupancy_grid import OccupancyGrid
from robopath_pso.pso_algorithm import PSOPlanner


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

planner = PSOPlanner(
    grid,
    num_particles=50,
    max_iterations=150,
    num_waypoints=5,
    seed=42,
)

start = (0.0, 0.0)
goal = (4.0, 0.0)

print("\n========== PSO PLANNING ==========")

print("Start:", start)
print("Goal:", goal)
print("Particles:", planner.num_particles)
print("Iterations:", planner.max_iterations)
print("Random seed:", planner.seed)

print("\nStarting optimization...\n")

path = planner.plan(start, goal)

print("\n========== PSO RESULTS ==========")

metrics = planner.get_metrics()

for key, value in metrics.items():

    if isinstance(value, float):

        print(f"{key}: {value:.4f}")

    else:

        print(f"{key}: {value}")

if path is None:

    print("\nNo feasible path found.")

    print(
        "This does not prove that "
        "a feasible path does not exist."
    )

    sys.exit(1)

print("\nOptimized path coordinates:")

for i, point in enumerate(path):

    print(
        f"Point {i}: "
        f"({point[0]:.4f}, "
        f"{point[1]:.4f})"
    )

# Verify returned path.
assert np.allclose(path[0], start)

print("\n[PASS] Start position")

assert np.allclose(path[-1], goal)

print("[PASS] Goal position")

assert planner.checker.is_path_free(path)

print("[PASS] Collision-free path")

assert len(path) == 7

print("[PASS] Path dimensions")

assert planner.fitness_evaluations == 7550

print("[PASS] Fitness evaluation count")

history = [
    item["global_best_fitness"]
    for item in planner.convergence_history
]

assert np.all(np.diff(history) <= 1e-9)

print("[PASS] Global best convergence")

print("\nInitial best fitness:", history[0])
print("Final best fitness:", history[-1])

if history[0] > 0:

    improvement = (
        (history[0] - history[-1])
        / history[0]
        * 100.0
    )

    print(
        f"Fitness improvement: "
        f"{improvement:.2f}%"
    )

print("\n====================================")
print("FIRST PSO PLANNING TEST PASSED")
print("====================================")
