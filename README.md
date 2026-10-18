# Reactive Following with Five Differential-Drive Robots (Webots + ROS 2)

Assignment 1, Intelligent Robotics, FEUP. Group 27 (Gr_A1_27).

## Authors
- Gonçalo de Abreu Matias (up202108703)
- Gabriela Rodrigues da Silva (up202206777)
- Gonçalo Guedes da Conceição (up202206456)
- Inês Martin Soares (up202108852)

## Overview
Five differential-drive robots move in a circular arena (radius 10 m). Each robot has a front 2D LiDAR
(4 m range, 100° field of view, 201 rays) and a purely reactive controller: only the current scan is used
(no GPS, no global localisation, no memory of the target). Without a visible neighbour, a robot follows its
own base curve; with a neighbour, it turns towards the nearest one. The collision-avoidance extensions can be
switched off. A single-sonar robot model is included as an alternative; it is not evaluated in the article.

## Requirements
- Webots R2025a
- ROS 2 Jazzy (Ubuntu 24.04) or ROS 2 Humble (Ubuntu 22.04)
- `ros-<distro>-webots-ros2` (provides `webots_ros2_driver`) and `python3-colcon-common-extensions`
- Tested with: Jazzy + Webots on Windows (ROS 2 in WSL2), and Humble in an Ubuntu VM with Webots on macOS

## Directory structure
```
.
├── README.md
├── run_experiments.py          # automated experiment sweep
└── arena_robots/               # ROS 2 package
    ├── arena_robots/           # circle_commander.py (controller), driver.py (cmd_vel -> wheel speeds),
    │                           # metrics_recorder.py, metrics_calculator.py
    ├── launch/                 # arena_launch.py (LiDAR), arena_sonar_launch.py, sonar_launch.py
    ├── protos/                 # TwoWheeler.proto, SonarTwoWheeler.proto
    ├── resource/               # URDF files used by webots_ros2_driver
    ├── worlds/                 # arena_empty.wbt (arena.wbt is regenerated at every launch)
    └── test/
```

## Build
```bash
source /opt/ros/<distro>/setup.bash
cd <repository root>
colcon build --symlink-install
source install/setup.bash
```

## Run
```bash
ros2 launch arena_robots arena_launch.py                    # LiDAR robots (default)
ros2 launch arena_robots arena_launch.py n_robots:=10 follow_intensity:=0.5 seed:=42
ros2 launch arena_robots sonar_launch.py                    # alternative sonar robots
```
If Webots runs on another machine than ROS 2, use `webots_ip:=<address of the Webots machine>`
(for WSL2: `webots_ip:=$(ip route show default | awk '{print $3}')`), or open Webots yourself and use
`start_webots:=false`.

## Main launch arguments
| Argument | Default | Meaning |
|---|---|---|
| `n_robots` | 5 | Number of robots, evenly spaced on a 3 m ring |
| `seed` | 0 | 0: all robots v = 0.5 m/s, ω = v²/3 ≈ 0.083 rad/s. N ≠ 0: reproducible per-robot v in [0.4, 0.6] m/s and ω in [−0.5, 0.5] rad/s |
| `linear`, `angular` | – | Same v [m/s] / ω [rad/s] for all robots |
| `linear_range`, `angular_range` | – | Per-robot values sampled from `"[min, max]"` |
| `follow_intensity` | 1.0 | Multiplies `follow_gain` (1.75); 0 disables following |
| `avoid` | 1.0 | 0 disables the collision-avoidance extensions |
| `stop_dist`, `detect_range`, `max_w` | 1.0, 4.0, 1.0 | Safety distance [m], detection range [m], angular speed scale [rad/s] |
| `sensor_noise` | 0.0 | Value given to the `noise` field of the Webots LiDAR |
| `duration`, `warmup` | 60, 5 | Run length and warm-up discarded from the statistics [s] |
| `record_metrics`, `results_dir`, `auto_shutdown`, `experiment_name` | true, experiment_results, false, – | Metrics recording (supervisor-based) |
| `start_webots`, `webots_ip` | true, 127.0.0.1 | Webots launch and connection |

## Controller (summary)
- No target: ω = ωᵢ (base curve), v constant.
- Target (nearest compact LiDAR cluster, distance d, bearing β): ω = sat(k·v·sin β / d), with
  k = `follow_gain` × `follow_intensity`; sat limits |ω| to 2.75 rad/s.
- With `avoid` on: a neighbour closer than `stop_dist` makes the robot turn away; a non-robot object (wall)
  makes it turn away; anything closer than 0.25 m makes it stop and rotate in place.

## Experiments
```bash
python3 run_experiments.py --list
python3 run_experiments.py --group follow        # also: robots, noise, linear_range, angular_range
python3 run_experiments.py --summary-only
```
Each run (120 s, seed 42, 5 s warm-up) writes `summary_*.json` and `timeseries_*.csv` to the results
directory; `sweep_summary.{md,csv,json}` aggregate them (default `experiment_results/sweep/`).
Metrics: robot and wall collisions, minimum distance, nearest-neighbour distance, polarisation, milling
order, control effort. The thresholds are set in `CollisionTracker` (`metrics_recorder.py`).
Note: the Webots-side recorder needs `WEBOTS_HOME` to point to a Webots installation that provides the
Python `controller` module.

## Tests
```bash
colcon test --packages-select arena_robots && colcon test-result --verbose
```

For more detailed guides, comparative scenarios, running simulations concurrently, and automated multi-run batch scripts, see [EXPERIMENTS.md](EXPERIMENTS.md).

For a complete beginner-to-advanced walkthrough on launching simulations and recording metrics, see [TUTORIAL.md](TUTORIAL.md).

For in-depth mathematical models, kinematic derivations, sensor specifications, and reactive behaviour rules, see [TECHNICAL_DETAILS.md](TECHNICAL_DETAILS.md).

To see what metrics are computed and how to log and analyze experiment outcomes, see [METRICS.md](METRICS.md).