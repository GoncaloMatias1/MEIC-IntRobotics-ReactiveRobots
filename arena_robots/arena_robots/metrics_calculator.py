import math
from typing import Dict, List, Tuple


def compute_polarization(velocities: List[Tuple[float, float]]) -> float:
    """
    Compute directional polarization (alignment) order parameter in [0, 1].

    Phi = 1 means all robots move in the exact same direction.
    Phi = 0 means completely disordered / opposing directions.
    """
    if not velocities:
        return 0.0

    sum_vx = 0.0
    sum_vy = 0.0
    valid_count = 0

    for vx, vy in velocities:
        speed = math.hypot(vx, vy)
        if speed > 1e-6:
            sum_vx += vx / speed
            sum_vy += vy / speed
            valid_count += 1

    if valid_count == 0:
        return 0.0

    return math.hypot(sum_vx, sum_vy) / valid_count


def compute_milling_order(
    positions: List[Tuple[float, float]],
    velocities: List[Tuple[float, float]],
) -> float:
    """
    Compute rotational milling order parameter in [0, 1] around arena center (0, 0).

    M = 1 means coherent rotational flow (all orbiting CW or all CCW).
    M = 0 means disordered or non-rotational motion.
    """
    if not positions or len(positions) != len(velocities):
        return 0.0

    total_ang_mom = 0.0
    valid_count = 0

    for (x, y), (vx, vy) in zip(positions, velocities):
        r = math.hypot(x, y)
        speed = math.hypot(vx, vy)
        if r > 1e-6 and speed > 1e-6:
            # 2D cross product: r x v = x*vy - y*vx
            cross = (x * vy - y * vx) / (r * speed)
            total_ang_mom += cross
            valid_count += 1

    if valid_count == 0:
        return 0.0

    return abs(total_ang_mom) / valid_count


def compute_pairwise_distances(
    positions: List[Tuple[float, float]],
) -> List[float]:
    """Compute Euclidean distances between all unique pairs of robots."""
    distances = []
    n = len(positions)
    for i in range(n):
        xi, yi = positions[i]
        for j in range(i + 1, n):
            xj, yj = positions[j]
            distances.append(math.hypot(xi - xj, yi - yj))
    return distances


def compute_nearest_neighbour_distances(
    positions: List[Tuple[float, float]],
) -> List[float]:
    """Compute distance to closest neighbour for each robot."""
    n = len(positions)
    if n < 2:
        return []

    nnds = []
    for i in range(n):
        xi, yi = positions[i]
        min_dist = float('inf')
        for j in range(n):
            if i == j:
                continue
            dist = math.hypot(xi - positions[j][0], yi - positions[j][1])
            if dist < min_dist:
                min_dist = dist
        nnds.append(min_dist)
    return nnds


class CollisionTracker:
    """Track discrete collision events with hysteresis to avoid over-counting."""

    def __init__(
        self,
        robot_collision_threshold: float = 0.20,
        separation_threshold: float = 0.25,
        wall_collision_threshold: float = 9.90,
    ):
        self.robot_collision_threshold = robot_collision_threshold
        self.separation_threshold = separation_threshold
        self.wall_collision_threshold = wall_collision_threshold

        self.active_robot_collisions: Dict[Tuple[int, int], bool] = {}
        self.active_wall_collisions: Dict[int, bool] = {}

        self.total_robot_collisions = 0
        self.total_wall_collisions = 0

    def update(
        self, positions: List[Tuple[float, float]]
    ) -> Tuple[int, int]:
        """Update collision state and return (new_robot_collisions, new_wall_collisions)."""
        new_robot_colls = 0
        new_wall_colls = 0
        n = len(positions)

        # Check pairwise robot collisions
        for i in range(n):
            xi, yi = positions[i]
            for j in range(i + 1, n):
                xj, yj = positions[j]
                d = math.hypot(xi - xj, yi - yj)
                pair = (i, j)

                if d < self.robot_collision_threshold:
                    if not self.active_robot_collisions.get(pair, False):
                        self.active_robot_collisions[pair] = True
                        self.total_robot_collisions += 1
                        new_robot_colls += 1
                elif d > self.separation_threshold:
                    self.active_robot_collisions[pair] = False

        # Check wall collisions
        for i in range(n):
            r = math.hypot(positions[i][0], positions[i][1])
            if r > self.wall_collision_threshold:
                if not self.active_wall_collisions.get(i, False):
                    self.active_wall_collisions[i] = True
                    self.total_wall_collisions += 1
                    new_wall_colls += 1
            else:
                self.active_wall_collisions[i] = False

        return new_robot_colls, new_wall_colls
