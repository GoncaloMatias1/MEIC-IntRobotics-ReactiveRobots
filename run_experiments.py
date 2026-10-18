#!/usr/bin/env python3
"""
Automated Parameter Sweep Experiment Runner.

Executes the suite of experiments evaluating collective behavior in the Webots arena:
- Baseline: 5 robots, noise=0, v=0.5m/s, w=1.0rad/s, follow=100%, seed=42 (duration: 120s)
- Variations (one factor at a time):
  1. Robot count: 10, 15, 20
  2. Sensor noise: 5%, 10%, 25%, 50%
  3. Follow intensity: 75%, 50%, 25%, 0%
  4. Linear velocity range: [0.4, 0.6], [0.2, 0.8], [0.8, 1.2], [0.6, 1.4] m/s
  5. Angular velocity range: [0.8, 1.2], [0.5, 1.5] rad/s

Usage:
  python3 run_experiments.py                        # Run all 18 experiments (2 mins each)
  python3 run_experiments.py --duration 10.0        # Fast test (10s each)
  python3 run_experiments.py --only baseline        # Run only baseline
  python3 run_experiments.py --group noise          # Run only sensor noise variations
  python3 run_experiments.py --list                 # List all experiment configurations
  python3 run_experiments.py --dry-run              # Print commands without executing
  python3 run_experiments.py --summary-only         # Generate summary report from existing runs
"""

import argparse
import csv
import glob
import json
import os
import subprocess
import sys
import time
from typing import Any, Dict, List, Optional


EXPERIMENTS: List[Dict[str, Any]] = [
    # 0. Baseline
    {
        "id": "baseline",
        "group": "baseline",
        "label": "Baseline",
        "varied_param": "None (Reference)",
        "varied_value": "Reference",
        "description": "5 robots, noise=0, v=0.5m/s, w=1.0rad/s, follow=100%, seed=42",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    # 1. Number of robots: 10, 15, 20
    {
        "id": "robots_10",
        "group": "robots",
        "label": "Robots: 10",
        "varied_param": "n_robots",
        "varied_value": "10",
        "description": "Robot density: 10 robots",
        "params": {
            "n_robots": 10,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "robots_15",
        "group": "robots",
        "label": "Robots: 15",
        "varied_param": "n_robots",
        "varied_value": "15",
        "description": "Robot density: 15 robots",
        "params": {
            "n_robots": 15,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "robots_20",
        "group": "robots",
        "label": "Robots: 20",
        "varied_param": "n_robots",
        "varied_value": "20",
        "description": "Robot density: 20 robots",
        "params": {
            "n_robots": 20,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    # 2. Sensor noise: 5%, 10%, 25%, 50%
    {
        "id": "noise_0.05",
        "group": "noise",
        "label": "Sensor Noise: 5%",
        "varied_param": "sensor_noise",
        "varied_value": "0.05 (5%)",
        "description": "Sensor noise: 5% (std dev 0.05)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.05,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "noise_0.10",
        "group": "noise",
        "label": "Sensor Noise: 10%",
        "varied_param": "sensor_noise",
        "varied_value": "0.10 (10%)",
        "description": "Sensor noise: 10% (std dev 0.10)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.10,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "noise_0.25",
        "group": "noise",
        "label": "Sensor Noise: 25%",
        "varied_param": "sensor_noise",
        "varied_value": "0.25 (25%)",
        "description": "Sensor noise: 25% (std dev 0.25)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.25,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "noise_0.50",
        "group": "noise",
        "label": "Sensor Noise: 50%",
        "varied_param": "sensor_noise",
        "varied_value": "0.50 (50%)",
        "description": "Sensor noise: 50% (std dev 0.50)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.50,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    # 3. Follow intensity: 75%, 50%, 25%, 0%
    {
        "id": "follow_0.75",
        "group": "follow",
        "label": "Follow Intensity: 75%",
        "varied_param": "follow_intensity",
        "varied_value": "0.75 (75%)",
        "description": "Follow intensity: 75%",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "0.75",
            "seed": 42,
        },
    },
    {
        "id": "follow_0.50",
        "group": "follow",
        "label": "Follow Intensity: 50%",
        "varied_param": "follow_intensity",
        "varied_value": "0.50 (50%)",
        "description": "Follow intensity: 50%",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "0.50",
            "seed": 42,
        },
    },
    {
        "id": "follow_0.25",
        "group": "follow",
        "label": "Follow Intensity: 25%",
        "varied_param": "follow_intensity",
        "varied_value": "0.25 (25%)",
        "description": "Follow intensity: 25%",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "0.25",
            "seed": 42,
        },
    },
    {
        "id": "follow_0.00",
        "group": "follow",
        "label": "Follow Intensity: 0%",
        "varied_param": "follow_intensity",
        "varied_value": "0.00 (0%)",
        "description": "Follow intensity: 0% (following disabled)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular": "1.0",
            "follow_intensity": "0.0",
            "seed": 42,
        },
    },
    # 4. Linear velocity range: [0.4, 0.6], [0.2, 0.8], [0.8, 1.2], [0.6, 1.4] m/s
    {
        "id": "linear_range_0.4_0.6",
        "group": "linear_range",
        "label": "Linear Range: [0.4, 0.6]",
        "varied_param": "linear_range",
        "varied_value": "[0.4, 0.6] m/s",
        "description": "Linear velocity range: [0.4, 0.6] m/s (mean 0.5)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear_range": "[0.4, 0.6]",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "linear_range_0.2_0.8",
        "group": "linear_range",
        "label": "Linear Range: [0.2, 0.8]",
        "varied_param": "linear_range",
        "varied_value": "[0.2, 0.8] m/s",
        "description": "Linear velocity range: [0.2, 0.8] m/s (mean 0.5, wider spread)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear_range": "[0.2, 0.8]",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "linear_range_0.8_1.2",
        "group": "linear_range",
        "label": "Linear Range: [0.8, 1.2]",
        "varied_param": "linear_range",
        "varied_value": "[0.8, 1.2] m/s",
        "description": "Linear velocity range: [0.8, 1.2] m/s (mean 1.0, higher speed)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear_range": "[0.8, 1.2]",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "linear_range_0.6_1.4",
        "group": "linear_range",
        "label": "Linear Range: [0.6, 1.4]",
        "varied_param": "linear_range",
        "varied_value": "[0.6, 1.4] m/s",
        "description": "Linear velocity range: [0.6, 1.4] m/s (mean 1.0, wider spread)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear_range": "[0.6, 1.4]",
            "angular": "1.0",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    # 5. Angular velocity range: [0.8, 1.2] and [0.5, 1.5] rad/s
    {
        "id": "angular_range_0.8_1.2",
        "group": "angular_range",
        "label": "Angular Range: [0.8, 1.2]",
        "varied_param": "angular_range",
        "varied_value": "[0.8, 1.2] rad/s",
        "description": "Angular velocity range: [0.8, 1.2] rad/s (mean 1.0)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular_range": "[0.8, 1.2]",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
    {
        "id": "angular_range_0.5_1.5",
        "group": "angular_range",
        "label": "Angular Range: [0.5, 1.5]",
        "varied_param": "angular_range",
        "varied_value": "[0.5, 1.5] rad/s",
        "description": "Angular velocity range: [0.5, 1.5] rad/s (mean 1.0, wider spread)",
        "params": {
            "n_robots": 5,
            "sensor_noise": 0.0,
            "linear": "0.5",
            "angular_range": "[0.5, 1.5]",
            "follow_intensity": "1.0",
            "seed": 42,
        },
    },
]


def to_wsl_path(win_path: str) -> str:
    """Convert Windows path (e.g. D:\\foo\\bar) to WSL path (/mnt/d/foo/bar)."""
    clean = os.path.abspath(win_path).replace('\\', '/')
    if len(clean) >= 2 and clean[1] == ':':
        drive = clean[0].lower()
        return f'/mnt/{drive}{clean[2:]}'
    return clean


def build_launch_command(
    exp: Dict[str, Any],
    results_dir: str,
    duration: float,
    warmup: float,
    webots_ip: str,
    start_webots: bool,
    launch_file: str = 'arena_launch.py',
) -> List[str]:
    """Construct ROS 2 launch command arguments."""
    cmd = [
        'ros2', 'launch', 'arena_robots', launch_file,
        f'experiment_name:={exp["id"]}',
        f'results_dir:={results_dir}',
        f'duration:={duration}',
        f'warmup:={warmup}',
        'auto_shutdown:=true',
        f'start_webots:={"true" if start_webots else "false"}',
        f'webots_ip:={webots_ip}',
    ]
    for param_name, param_val in exp['params'].items():
        val_str = str(param_val)
        if ' ' in val_str and not (val_str.startswith('"') and val_str.endswith('"')):
            cmd.append(f'{param_name}:="{val_str}"')
        else:
            cmd.append(f'{param_name}:={val_str}')
    return cmd


def execute_simulation(
    cmd: List[str],
    is_windows: bool,
    workspace_dir: str,
    dry_run: bool = False,
) -> int:
    """Execute simulation command, automatically sourcing ROS 2 and workspace overlay."""
    if dry_run:
        print('[DRY-RUN] Command:')
        if is_windows:
            wsl_dir = to_wsl_path(workspace_dir)
            ros_cmd = (
                f"cd '{wsl_dir}' && "
                'source /opt/ros/jazzy/setup.bash && '
                'source install/setup.bash && '
                + ' '.join(cmd)
            )
            print(f'wsl bash -c "{ros_cmd}"')
        else:
            ros_cmd = (
                f"cd '{workspace_dir}' && "
                'source /opt/ros/jazzy/setup.bash && '
                'source install/setup.bash && '
                + ' '.join(cmd)
            )
            print(f'bash -c "{ros_cmd}"')
        return 0

    if is_windows:
        wsl_dir = to_wsl_path(workspace_dir)
        ros_cmd = (
            f"cd '{wsl_dir}' && "
            'source /opt/ros/jazzy/setup.bash && '
            'source install/setup.bash && '
            + ' '.join(cmd)
        )
        full_cmd = ['wsl', 'bash', '-c', ros_cmd]
    else:
        # On Linux / WSL, run inside bash ensuring environment is sourced
        setup_script = os.path.join(workspace_dir, 'install', 'setup.bash')
        ros_setup = '/opt/ros/jazzy/setup.bash'
        bash_cmds = [f"cd '{workspace_dir}'"]
        if os.path.exists(ros_setup):
            bash_cmds.append(f"source '{ros_setup}'")
        if os.path.exists(setup_script):
            bash_cmds.append(f"source '{setup_script}'")
        bash_cmds.append(' '.join(cmd))
        full_cmd = ['bash', '-c', ' && '.join(bash_cmds)]

    proc = subprocess.run(full_cmd)
    return proc.returncode


def generate_summary(results_dir: str, exp_list: List[Dict[str, Any]]):
    """Aggregate all summary_*.json files into consolidated reports."""
    summary_data = []

    for exp in exp_list:
        pattern = os.path.join(results_dir, f'summary_{exp["id"]}_*.json')
        matching_files = glob.glob(pattern)
        if not matching_files:
            continue
        # Pick latest matching file
        latest_file = max(matching_files, key=os.path.getmtime)
        try:
            with open(latest_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            data['_exp_label'] = exp['label']
            data['_exp_group'] = exp['group']
            data['_varied_param'] = exp['varied_param']
            data['_varied_value'] = exp['varied_value']
            summary_data.append(data)
        except Exception as e:
            print(f'Warning: Could not parse {latest_file}: {e}')

    if not summary_data:
        print(f'No summary files found in {results_dir} matching experiment IDs.')
        return

    # Write summary JSON
    out_json = os.path.join(results_dir, 'sweep_summary.json')
    with open(out_json, 'w', encoding='utf-8') as f:
        json.dump(summary_data, f, indent=2)

    # Write summary CSV
    out_csv = os.path.join(results_dir, 'sweep_summary.csv')
    fieldnames = [
        'experiment_name', '_exp_label', '_exp_group', '_varied_param', '_varied_value',
        'n_robots', 'sensor_noise', 'follow_intensity', 'linear_param', 'angular_param',
        'total_robot_collisions', 'total_wall_collisions', 'min_distance_overall',
        'time_in_danger_percent', 'mean_polarization', 'std_polarization',
        'mean_milling_order', 'std_milling_order', 'mean_nearest_neighbour_distance',
        'std_nearest_neighbour_distance', 'mean_control_effort', 'mean_speed',
        'evaluation_duration_sec',
    ]
    with open(out_csv, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames, extrasaction='ignore')
        writer.writeheader()
        for row in summary_data:
            writer.writerow(row)

    # Write summary Markdown
    out_md = os.path.join(results_dir, 'sweep_summary.md')
    with open(out_md, 'w', encoding='utf-8') as f:
        f.write('# Parameter Sweep Summary Report\n\n')
        f.write(f'Generated on: {time.strftime("%Y-%m-%d %H:%M:%S")}\n\n')
        f.write('| Experiment | Parameter Varied | Value | Robot Coll. | Wall Coll. | Min Dist (m) | Polarization | Milling Order | NND (m) | Danger % | Effort |\n')
        f.write('| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |\n')
        for r in summary_data:
            pol = f"{r.get('mean_polarization', 0):.3f} ± {r.get('std_polarization', 0):.3f}"
            mill = f"{r.get('mean_milling_order', 0):.3f} ± {r.get('std_milling_order', 0):.3f}"
            nnd = f"{r.get('mean_nearest_neighbour_distance', 0):.3f} ± {r.get('std_nearest_neighbour_distance', 0):.3f}"
            f.write(
                f"| {r.get('_exp_label', r['experiment_name'])} "
                f"| {r.get('_varied_param', '-')} "
                f"| {r.get('_varied_value', '-')} "
                f"| {r.get('total_robot_collisions', 0)} "
                f"| {r.get('total_wall_collisions', 0)} "
                f"| {r.get('min_distance_overall', 0):.3f} "
                f"| {pol} "
                f"| {mill} "
                f"| {nnd} "
                f"| {r.get('time_in_danger_percent', 0):.1f}% "
                f"| {r.get('mean_control_effort', 0):.2f} |\n"
            )

    # Print Table to Terminal
    print('\n' + '=' * 110)
    print(f'EXPERIMENT SWEEP RESULTS SUMMARY ({len(summary_data)} runs completed)')
    print('=' * 110)
    header = f"{'Experiment':<25} {'Parameter':<18} {'R-Coll':<8} {'W-Coll':<8} {'MinD(m)':<9} {'Polarization':<16} {'Milling':<16} {'NND(m)':<16}"
    print(header)
    print('-' * 110)
    for r in summary_data:
        pol_str = f"{r.get('mean_polarization', 0):.2f}±{r.get('std_polarization', 0):.2f}"
        mill_str = f"{r.get('mean_milling_order', 0):.2f}±{r.get('std_milling_order', 0):.2f}"
        nnd_str = f"{r.get('mean_nearest_neighbour_distance', 0):.2f}±{r.get('std_nearest_neighbour_distance', 0):.2f}"
        print(
            f"{r.get('_exp_label', r['experiment_name']):<25} "
            f"{r.get('_varied_value', '-'):<18} "
            f"{r.get('total_robot_collisions', 0):<8} "
            f"{r.get('total_wall_collisions', 0):<8} "
            f"{r.get('min_distance_overall', 0):<9.3f} "
            f"{pol_str:<16} "
            f"{mill_str:<16} "
            f"{nnd_str:<16}"
        )
    print('=' * 110)
    print(f'Reports saved to:\n  - {out_json}\n  - {out_csv}\n  - {out_md}\n')


def main():
    parser = argparse.ArgumentParser(
        description='Automated Parameter Sweep Experiment Runner for Swarm Simulations.'
    )
    parser.add_argument(
        '--only',
        type=str,
        default=None,
        help='Run only a specific experiment by ID (e.g. baseline, robots_10, noise_0.10)',
    )
    parser.add_argument(
        '--group',
        type=str,
        default=None,
        choices=['baseline', 'robots', 'noise', 'follow', 'linear_range', 'angular_range'],
        help='Run only a specific parameter group',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=120.0,
        help='Simulation duration in seconds for each run (default: 120.0 = 2 minutes)',
    )
    parser.add_argument(
        '--warmup',
        type=float,
        default=5.0,
        help='Warmup time in seconds (default: 5.0)',
    )
    parser.add_argument(
        '--results-dir',
        type=str,
        default='experiment_results/sweep',
        help='Directory to store experiment CSV and JSON files (default: experiment_results/sweep)',
    )
    parser.add_argument(
        '--webots-ip',
        type=str,
        default='127.0.0.1',
        help='IP address of Webots host machine (default: 127.0.0.1)',
    )
    parser.add_argument(
        '--no-start-webots',
        action='store_true',
        help='Do not start Webots automatically (if Webots is already running)',
    )
    parser.add_argument(
        '--delay',
        type=float,
        default=3.0,
        help='Cooldown delay in seconds between simulations for clean Webots exit (default: 3.0)',
    )
    parser.add_argument(
        '--dry-run',
        action='store_true',
        help='Print commands without executing them',
    )
    parser.add_argument(
        '--list',
        action='store_true',
        help='List all available experiment configurations and exit',
    )
    parser.add_argument(
        '--summary-only',
        action='store_true',
        help='Do not run simulations; only compile summary table from existing result files',
    )
    parser.add_argument(
        '--launch-file',
        type=str,
        default='arena_launch.py',
        help='Launch file to use (default: arena_launch.py, or arena_sonar_launch.py)',
    )

    args = parser.parse_args()

    if args.list:
        print(f"\nConfigured Experiments ({len(EXPERIMENTS)} total):")
        print(f"{'#':<3} {'ID':<25} {'Group':<14} {'Description'}")
        print('-' * 90)
        for idx, exp in enumerate(EXPERIMENTS, start=1):
            print(f"{idx:<3} {exp['id']:<25} {exp['group']:<14} {exp['description']}")
        print()
        sys.exit(0)

    # Filter experiments
    target_exps = EXPERIMENTS
    if args.only:
        target_exps = [e for e in EXPERIMENTS if e['id'].lower() == args.only.lower()]
        if not target_exps:
            print(f"Error: Unknown experiment ID '{args.only}'. Run with --list to see all IDs.")
            sys.exit(1)
    elif args.group:
        target_exps = [e for e in EXPERIMENTS if e['group'].lower() == args.group.lower()]
        if not target_exps:
            print(f"Error: Unknown group '{args.group}'.")
            sys.exit(1)

    os.makedirs(args.results_dir, exist_ok=True)

    if args.summary_only:
        generate_summary(args.results_dir, EXPERIMENTS)
        sys.exit(0)

    is_windows = sys.platform.startswith('win')
    workspace_dir = os.path.abspath(os.path.dirname(__file__))

    total = len(target_exps)
    print('\n' + '=' * 80)
    print(f'Starting Automated Parameter Sweep: {total} experiment(s) queued')
    print(f'Simulation Duration per run: {args.duration}s simulated time')
    print(f'Results Directory: {args.results_dir}')
    print(f'Host Platform: {"Windows (WSL bridge)" if is_windows else "Linux (native ROS 2)"}')
    print('=' * 80 + '\n')

    start_time = time.time()
    for index, exp in enumerate(target_exps, start=1):
        print(f'\n[{index}/{total}] >>> RUNNING: {exp["label"]} ({exp["id"]})')
        print(f'        Parameters: {exp["params"]}')

        cmd = build_launch_command(
            exp=exp,
            results_dir=args.results_dir,
            duration=args.duration,
            warmup=args.warmup,
            webots_ip=args.webots_ip,
            start_webots=not args.no_start_webots,
            launch_file=args.launch_file,
        )

        code = execute_simulation(
            cmd=cmd,
            is_windows=is_windows,
            workspace_dir=workspace_dir,
            dry_run=args.dry_run,
        )

        if code != 0 and not args.dry_run:
            print(f'Warning: Experiment {exp["id"]} returned exit code {code}')

        if index < total and not args.dry_run:
            print(f'Cooldown pause ({args.delay}s) before next run...')
            time.sleep(args.delay)

    elapsed_sweep = time.time() - start_time
    print(f'\nAll {total} simulations finished in {elapsed_sweep:.1f}s.')

    if not args.dry_run:
        print('\nCompiling summary statistics...')
        generate_summary(args.results_dir, EXPERIMENTS)


if __name__ == '__main__':
    main()
