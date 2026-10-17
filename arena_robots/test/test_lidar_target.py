import math

from arena_robots.circle_commander import compute_curve_following, find_compact_target

from sensor_msgs.msg import LaserScan


def make_scan():
    scan = LaserScan()
    scan.angle_min = -math.radians(50.0)
    scan.angle_increment = math.radians(2.0)
    scan.range_min = 0.05
    scan.range_max = 4.0
    scan.ranges = [math.inf] * 51
    return scan


def test_rejects_broad_wall_return():
    scan = make_scan()
    scan.ranges = [3.0] * 51

    assert find_compact_target(scan, 4.0) is None


def test_detects_compact_neighbour_and_bearing():
    scan = make_scan()
    ranges = list(scan.ranges)
    ranges[36:40] = [2.2, 1.8, 1.8, 2.2]
    scan.ranges = ranges

    target = find_compact_target(scan, 4.0)

    assert target is not None
    assert math.isclose(target[0], 1.8, abs_tol=1e-6)
    assert target[1] > 0.0


def test_detects_neighbour_on_other_side():
    scan = make_scan()
    ranges = list(scan.ranges)
    ranges[11:15] = [2.2, 1.8, 1.8, 2.2]
    scan.ranges = ranges

    target = find_compact_target(scan, 4.0)

    assert target is not None
    assert target[1] < 0.0


def test_prefers_compact_neighbour_over_broad_wall():
    scan = make_scan()
    scan.ranges = [3.0] * 51
    ranges = list(scan.ranges)
    ranges[36:40] = [2.2, 1.8, 1.8, 2.2]
    scan.ranges = ranges

    target = find_compact_target(scan, 4.0)

    assert target is not None
    assert math.isclose(target[0], 1.8, abs_tol=1e-6)
    assert target[1] > 0.0


def test_curve_following_orbits_a_detected_neighbour():
    left = compute_curve_following(0.8, 1.5, 0.5, 1.0)
    right = compute_curve_following(-0.8, 1.5, 0.5, 1.0)

    assert left[0] > 0.0
    assert left[1] > 0.0
    assert right[0] > 0.0
    assert right[1] < 0.0
    assert abs(left[1]) > 0.1
    assert abs(right[1]) > 0.1
