import importlib.util
import math
import os

from arena_robots.circle_commander import get_robot_params, parse_range


def _load_launch_module(filename):
    launch_dir = os.path.join(os.path.dirname(__file__), '..', 'launch')
    file_path = os.path.join(launch_dir, filename)
    module_name = f'_launch_{os.path.splitext(filename)[0]}'
    spec = importlib.util.spec_from_file_location(module_name, file_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_parse_range_formats():
    assert parse_range(None) is None
    assert parse_range('') is None
    assert parse_range('  ') is None

    assert parse_range(0.5) == (0.5, 0.5)
    assert parse_range('0.5') == (0.5, 0.5)
    assert parse_range('1.0') == (1.0, 1.0)

    assert parse_range('[0.4, 0.6]') == (0.4, 0.6)
    assert parse_range('0.4, 0.6') == (0.4, 0.6)
    assert parse_range('0.4,0.6') == (0.4, 0.6)
    assert parse_range('0.4:0.6') == (0.4, 0.6)
    assert parse_range('(0.8, 1.2)') == (0.8, 1.2)


def test_get_robot_params_baseline():
    # Baseline: linear=0.5, angular=1.0, seed=42, n_robots=5
    # All robots should have identical velocities
    params = get_robot_params(seed_val=42, n_robots=5, linear=0.5, angular=1.0)
    assert len(params) == 5
    for i in range(1, 6):
        v, w = params[f'robot_{i}']
        assert math.isclose(v, 0.5, abs_tol=1e-5)
        assert math.isclose(w, 1.0, abs_tol=1e-5)


def test_get_robot_params_linear_range():
    # Range [0.4, 0.6], identical angular=1.0, seed=42
    params1 = get_robot_params(
        seed_val=42, n_robots=5, linear_range='[0.4, 0.6]', angular=1.0
    )
    params2 = get_robot_params(
        seed_val=42, n_robots=5, linear_range='[0.4, 0.6]', angular=1.0
    )

    # Deterministic across calls with seed 42
    assert params1 == params2

    # Linear speeds must be in [0.4, 0.6] and not all identical
    linear_speeds = [params1[f'robot_{i}'][0] for i in range(1, 6)]
    for v in linear_speeds:
        assert 0.4 <= v <= 0.6
    assert len(set(linear_speeds)) > 1  # Verify randomness / variability

    # Angular speeds must remain identical at 1.0
    for i in range(1, 6):
        assert math.isclose(params1[f'robot_{i}'][1], 1.0, abs_tol=1e-5)


def test_get_robot_params_angular_range():
    # Identical linear=0.5, range [0.8, 1.2], seed=42
    params = get_robot_params(
        seed_val=42, n_robots=5, linear=0.5, angular_range='[0.8, 1.2]'
    )

    # Linear speeds identical at 0.5
    for i in range(1, 6):
        assert math.isclose(params[f'robot_{i}'][0], 0.5, abs_tol=1e-5)

    # Angular speeds in [0.8, 1.2] with variation
    angular_speeds = [params[f'robot_{i}'][1] for i in range(1, 6)]
    for w in angular_speeds:
        assert 0.8 <= w <= 1.2
    assert len(set(angular_speeds)) > 1


def test_get_robot_params_dynamic_n_robots():
    for count in (10, 15, 20):
        params = get_robot_params(seed_val=42, n_robots=count, linear=0.5, angular=1.0)
        assert len(params) == count
        assert f'robot_{count}' in params


def test_launch_descriptions_have_experiment_parameters():
    arena_mod = _load_launch_module('arena_launch.py')
    sonar_mod = _load_launch_module('arena_sonar_launch.py')

    expected_args = [
        'sensor_noise',
        'seed',
        'duration',
        'auto_shutdown',
        'n_robots',
        'experiment_name',
        'linear',
        'angular',
        'linear_range',
        'angular_range',
    ]

    for mod in (arena_mod, sonar_mod):
        ld = mod.generate_launch_description()
        declared_args = {
            entity.name
            for entity in ld.entities
            if hasattr(entity, 'name')
        }
        for arg in expected_args:
            assert arg in declared_args, f"Argument '{arg}' missing in {mod.__name__}"


def test_run_experiments_configuration_list():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
    run_exp_path = os.path.join(repo_root, 'run_experiments.py')
    spec = importlib.util.spec_from_file_location('run_experiments', run_exp_path)
    run_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(run_mod)

    experiments = run_mod.EXPERIMENTS
    assert len(experiments) == 18

    ids = [e['id'] for e in experiments]
    assert len(ids) == len(set(ids)), 'Experiment IDs must be unique'
    assert 'baseline' in ids
    assert 'robots_10' in ids
    assert 'noise_0.05' in ids
    assert 'follow_0.75' in ids
    assert 'linear_range_0.4_0.6' in ids
    assert 'angular_range_0.8_1.2' in ids
