import math

from arena_robots.circle_commander import compute_sonar_cmd, get_robot_params


def test_sonar_out_of_range():
    # When distance is beyond detect_range or max_range, or invalid, no steering command
    assert compute_sonar_cmd(
        distance=4.5, min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=0.25, stop_dist=1.0, detect_range=4.0, max_w=1.0
    ) is None

    assert compute_sonar_cmd(
        distance=float('inf'), min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=0.25, stop_dist=1.0, detect_range=4.0, max_w=1.0
    ) is None

    assert compute_sonar_cmd(
        distance=0.01, min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=0.25, stop_dist=1.0, detect_range=4.0, max_w=1.0
    ) is None


def test_sonar_escape_turn_away():
    # Too close: distance < stop_dist (1.0m) -> sharp evasion
    # Robot with positive curvature (counter-clockwise / left) turns away
    cmd_ccw = compute_sonar_cmd(
        distance=0.8, min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=0.5, stop_dist=1.0, detect_range=4.0, max_w=1.0
    )
    assert math.isclose(cmd_ccw, 2.75, abs_tol=1e-5)

    # Robot with negative curvature (clockwise / right) turns away in opposite direction
    cmd_cw = compute_sonar_cmd(
        distance=0.8, min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=-0.5, stop_dist=1.0, detect_range=4.0, max_w=1.0
    )
    assert math.isclose(cmd_cw, -2.75, abs_tol=1e-5)


def test_sonar_following_zone():
    # In following zone: stop_dist <= distance < detect_range
    cmd = compute_sonar_cmd(
        distance=2.5, min_range=0.05, max_range=4.0,
        v_nom=0.75, w_nom=0.4, stop_dist=1.0, detect_range=4.0, max_w=1.0
    )
    assert math.isclose(cmd, 0.4, abs_tol=1e-5)


def test_seed_robot_params_reproducibility():
    # Fixed seed must produce deterministic velocities and idle turning angles
    params_a = get_robot_params(42)
    params_b = get_robot_params(42)
    assert params_a == params_b

    # Different seeds must produce different parameters
    params_c = get_robot_params(99)
    assert params_a != params_c

    # Zero-seed should still be deterministic and circular from startup
    params_zero = get_robot_params(0)
    assert params_zero == {
        'robot_1': (0.52, 0.156),
        'robot_2': (0.51, 0.1615),
        'robot_3': (0.50, 0.1667),
        'robot_4': (0.49, 0.1715),
        'robot_5': (0.48, 0.176),
    }

    # Check bounds and individuality
    velocities = [v for v, _ in params_a.values()]
    turn_angles = [w for _, w in params_a.values()]

    assert len(velocities) == 5
    for v in velocities:
        assert 0.40 <= v <= 0.60
    for w in turn_angles:
        assert -0.50 <= w <= 0.50
        assert abs(w) >= 0.15
