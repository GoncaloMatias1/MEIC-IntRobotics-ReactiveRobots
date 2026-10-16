import math

from arena_robots.metrics_calculator import (
    CollisionTracker,
    compute_milling_order,
    compute_nearest_neighbour_distances,
    compute_pairwise_distances,
    compute_polarization,
)


def test_polarization():
    # All moving East (+x) -> polarization = 1.0
    vels_aligned = [(0.5, 0.0), (0.4, 0.0), (0.6, 0.0)]
    assert math.isclose(compute_polarization(vels_aligned), 1.0, abs_tol=1e-5)

    # Opposing directions -> polarization = 0.0
    vels_opposed = [(0.5, 0.0), (-0.5, 0.0)]
    assert math.isclose(compute_polarization(vels_opposed), 0.0, abs_tol=1e-5)


def test_milling_order():
    # Robots circulating counter-clockwise on a circle of radius 3
    # Robot 1 at (3, 0) moving (0, 0.5)
    # Robot 2 at (0, 3) moving (-0.5, 0)
    # Robot 3 at (-3, 0) moving (0, -0.5)
    # Robot 4 at (0, -3) moving (0.5, 0)
    pos = [(3.0, 0.0), (0.0, 3.0), (-3.0, 0.0), (0.0, -3.0)]
    vel = [(0.0, 0.5), (-0.5, 0.0), (0.0, -0.5), (0.5, 0.0)]

    mill = compute_milling_order(pos, vel)
    assert math.isclose(mill, 1.0, abs_tol=1e-5)

    # Robots moving purely outwards (radially) -> milling = 0.0
    vel_radial = [(0.5, 0.0), (0.0, 0.5), (-0.5, 0.0), (0.0, -0.5)]
    assert math.isclose(compute_milling_order(pos, vel_radial), 0.0, abs_tol=1e-5)


def test_pairwise_and_nnd():
    pos = [(0.0, 0.0), (1.0, 0.0), (4.0, 0.0)]
    pw = compute_pairwise_distances(pos)
    assert len(pw) == 3
    assert math.isclose(pw[0], 1.0)
    assert math.isclose(pw[1], 4.0)
    assert math.isclose(pw[2], 3.0)

    nnd = compute_nearest_neighbour_distances(pos)
    assert len(nnd) == 3
    assert math.isclose(nnd[0], 1.0)  # closest to (0,0) is (1,0) at dist 1
    assert math.isclose(nnd[1], 1.0)  # closest to (1,0) is (0,0) at dist 1
    assert math.isclose(nnd[2], 3.0)  # closest to (4,0) is (1,0) at dist 3


def test_collision_tracker():
    tracker = CollisionTracker(robot_collision_threshold=0.20, separation_threshold=0.25)
    # Safe distance
    pos_safe = [(0.0, 0.0), (1.0, 0.0)]
    new_r, new_w = tracker.update(pos_safe)
    assert new_r == 0 and new_w == 0

    # Collision occurs
    pos_collision = [(0.0, 0.0), (0.15, 0.0)]
    new_r, new_w = tracker.update(pos_collision)
    assert new_r == 1
    assert tracker.total_robot_collisions == 1

    # Remaining in collision should not trigger a new event (hysteresis)
    new_r, new_w = tracker.update(pos_collision)
    assert new_r == 0
    assert tracker.total_robot_collisions == 1

    # Separate past hysteresis threshold
    pos_separated = [(0.0, 0.0), (0.30, 0.0)]
    tracker.update(pos_separated)

    # Second collision
    new_r, new_w = tracker.update(pos_collision)
    assert new_r == 1
    assert tracker.total_robot_collisions == 2
