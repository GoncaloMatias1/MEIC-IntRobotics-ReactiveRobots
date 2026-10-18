import importlib.util
import math
import os
import random

from arena_robots.circle_commander import compute_sonar_cmd, find_compact_target
from sensor_msgs.msg import LaserScan


def _load_launch_module(filename):
    launch_dir = os.path.join(os.path.dirname(__file__), '..', 'launch')
    file_path = os.path.join(launch_dir, filename)
    module_name = f'_launch_{os.path.splitext(filename)[0]}'
    spec = importlib.util.spec_from_file_location(module_name, file_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_proto_sensor_noise_defaults():
    # Verify TwoWheeler.proto has noise field defaulting to 0
    proto_dir = os.path.join(os.path.dirname(__file__), '..', 'protos')
    twowheeler_path = os.path.join(proto_dir, 'TwoWheeler.proto')
    with open(twowheeler_path, 'r', encoding='utf-8') as f:
        content = f.read()
    assert (
        'field SFFloat    noise       0' in content
        or 'field SFFloat noise 0' in content
    )
    assert 'noise IS noise' in content

    # Verify SonarTwoWheeler.proto has noise field defaulting to 0
    sonar_proto_path = os.path.join(proto_dir, 'SonarTwoWheeler.proto')
    with open(sonar_proto_path, 'r', encoding='utf-8') as f:
        sonar_content = f.read()
    assert (
        'field SFFloat    noise       0' in sonar_content
        or 'field SFFloat noise 0' in sonar_content
    )
    assert 'noiseVal' in sonar_content


def test_launch_descriptions_have_sensor_noise_default():
    arena_mod = _load_launch_module('arena_launch.py')
    sonar_mod = _load_launch_module('arena_sonar_launch.py')

    for mod in (arena_mod, sonar_mod):
        ld = mod.generate_launch_description()
        declared_args = {
            entity.name: entity.default_value[0].text
            for entity in ld.entities
            if (
                hasattr(entity, 'name')
                and hasattr(entity, 'default_value')
                and entity.default_value
            )
        }
        assert 'sensor_noise' in declared_args
        assert declared_args['sensor_noise'] == '0.0'


def test_sonar_cmd_robust_to_gaussian_noise():
    # Test sonar control logic with simulated gaussian sensor noise
    rng = random.Random(42)
    noise_sigma = 0.03  # 3 cm standard deviation
    true_distance = 2.0  # Safe following zone

    for _ in range(50):
        noisy_distance = true_distance + rng.gauss(0.0, noise_sigma)
        cmd = compute_sonar_cmd(
            distance=noisy_distance,
            min_range=0.05,
            max_range=4.0,
            v_nom=0.75,
            w_nom=0.3,
            stop_dist=1.0,
            detect_range=4.0,
            max_w=1.0,
        )
        # Should consistently stay in following zone
        assert cmd is not None
        assert math.isclose(cmd, 0.3, abs_tol=1e-5)


def test_lidar_compact_target_robust_to_gaussian_noise():
    # Test lidar cluster extraction with simulated sensor noise
    rng = random.Random(123)
    noise_sigma = 0.02  # 2 cm standard deviation

    scan = LaserScan()
    scan.angle_min = -math.radians(50.0)
    scan.angle_increment = math.radians(2.0)
    scan.range_min = 0.05
    scan.range_max = 4.0
    scan.ranges = [float('inf')] * 51

    # Place a target with some noise added to each ray
    base_dist = 1.8
    for idx in range(36, 40):
        noise = rng.gauss(0.0, noise_sigma)
        scan.ranges[idx] = base_dist + noise

    target = find_compact_target(scan, detect_range=4.0)
    assert target is not None
    distance, bearing = target
    assert math.isclose(distance, base_dist, abs_tol=0.05)
    assert bearing > 0.0
