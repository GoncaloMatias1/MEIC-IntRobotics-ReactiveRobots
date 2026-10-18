# Simulation Experiments Guide

This guide details how to launch and configure multiple simulation experiments in the Webots and ROS 2 environment, covering different robot sensor types, seeds, parameter variations, concurrent simulations, and automated batch runs.

---

## 1. Available Robot Types & Launch Files

| Robot Type | Sensor Type | Key Characteristics | Launch File |
| :--- | :--- | :--- | :--- |
| **TwoWheeler** | **1D Lidar** | 100° FOV horizontal laser scan, bearing estimation, compact target vs arena wall discrimination | `arena_launch.py` |
| **SonarTwoWheeler** | **Single Sonar** | 1 distance reading over 0.6 rad (~34°) cone (120 rays tilted +17° upward), range up to 4m, turn-bias avoidance | `sonar_launch.py` (or `arena_sonar_launch.py`) |

Both experiments operate within the same 10-meter radius circular arena with 5 differential-drive robots.

---

## 2. Configurable Launch Parameters

You can override any parameter directly on the command line using the `parameter:=value` syntax:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `seed` | int | `0` | Pseudo-random seed for Webots simulation (`WorldInfo.randomSeed`) and initial robot velocities. `0` = non-deterministic (time-based). |
| `sensor_noise` | float | `0.0` | Standard deviation of Gaussian sensor noise added by Webots (meters for Lidar, relative fraction for Sonar). Default `0.0` (none / noise-free). |
| `linear` | float | `''` | Identical nominal linear speed in $m/s$ for all robots (e.g. `0.5`). |
| `angular` | float | `''` | Identical nominal angular speed in $rad/s$ for all robots (e.g. `1.0`). |
| `linear_range` | string | `''` | Range `"[min, max]"` to sample linear speed per robot based on seed (e.g. `"[0.4, 0.6]"`). |
| `angular_range` | string | `''` | Range `"[min, max]"` to sample angular speed per robot based on seed (e.g. `"[0.8, 1.2]"`). |
| `follow_intensity` | float/string | `1.0` | Follow intensity factor between 0.0 and 1.0 (or percentage e.g. `0.75` or `75%`). Scales nominal `follow_gain`. |
| `experiment_name` | string | `''` | Custom label prefix for recorded CSV time-series and summary JSON files. |
| `v_nom` | float | `0.75` | Nominal forward speed in $m/s$ (fallback if linear not specified). |
| `stop_dist` | float | `1.0` | Safe distance threshold ($m$). When an obstacle is closer, the robot executes an evasion maneuver. |
| `detect_range` | float | `4.0` | Maximum detection range ($m$) for following neighbours. |
| `max_w` | float | `1.0` | Maximum steering angular velocity ($rad/s$). |
| `follow_gain` | float | `1.75` | Base gain for steering toward neighbours (in `arena_launch.py`). |
| `start_webots` | bool | `true` | Automatically starts the Webots GUI (`false` if Webots is already running). |
| `webots_ip` | string | `127.0.0.1` | IP address of the machine hosting the Webots instance (useful when bridging from WSL). |
| `n_robots` | int | `5` | Number of robots in the arena. Dynamically spawns robots evenly spaced along the 3m ring. |
| `duration` | float | `60.0` | Simulation experiment duration in seconds (`0` for indefinite). |
| `warmup` | float | `5.0` | Warmup stabilization time in seconds before recording post-transient metrics. |
| `record_metrics` | bool | `true` | When `true`, automatically launches the `metrics_recorder` supervisor node. |
| `results_dir` | string | `experiment_results` | Directory where CSV and summary JSON metrics are stored. |
| `auto_shutdown` | bool | `false` | When `true`, automatically shuts down the simulation once duration completes. |

---

## 3. Launching Individual Simulations

Individual simulations can always be launched directly with complete control over parameters:

### Baseline Simulation
5 robots, no sensor noise, identical velocities ($v = 0.5\text{ m/s}$, $\omega = 1.0\text{ rad/s}$), maximum follow intensity ($100\%$), seed 42, 2-minute duration:
```bash
ros2 launch arena_robots arena_launch.py \
  seed:=42 \
  n_robots:=5 \
  sensor_noise:=0.0 \
  linear:=0.5 \
  angular:=1.0 \
  follow_intensity:=1.0 \
  duration:=120.0 \
  auto_shutdown:=true \
  experiment_name:=baseline
```

### Varying Velocity Ranges
Velocities are sampled randomly from the specified range using seed 42:
* **Linear Velocity Range $[0.4, 0.6]\text{ m/s}$:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 linear_range:="[0.4, 0.6]" angular:=1.0
  ```
* **Wide Linear Velocity Range $[0.2, 0.8]\text{ m/s}$:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 linear_range:="[0.2, 0.8]" angular:=1.0
  ```
* **Angular Velocity Range $[0.8, 1.2]\text{ rad/s}$:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 linear:=0.5 angular_range:="[0.8, 1.2]"
  ```

### Varying Follow Intensity
* **50% Follow Intensity:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 linear:=0.5 angular:=1.0 follow_intensity:=0.50
  ```
* **0% Follow Intensity (Following completely disabled):**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 linear:=0.5 angular:=1.0 follow_intensity:=0.0
  ```

### Varying Robot Density
* **10, 15, or 20 Robots:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 n_robots:=10 linear:=0.5 angular:=1.0
  ```

### Varying Sensor Noise
* **5%, 10%, 25%, 50% Sensor Noise:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42 sensor_noise:=0.10 linear:=0.5 angular:=1.0
  ```

---

## 4. Automated Parameter Sweep (`run_experiments.py`)

A separate dedicated script, `run_experiments.py` (and bash wrapper `run_experiments.sh`), automates the full parameter sweep defined in the evaluation plan:

### Experimental Plan (18 Runs Total, 2 Minutes Each)
1. **Baseline (1 run):** 5 robots, noise = 0, $v = 0.5\text{ m/s}$, $\omega = 1.0\text{ rad/s}$, follow = 100%, seed = 42.
2. **Number of Robots (3 runs):** 10, 15, and 20 robots.
3. **Sensor Noise (4 runs):** 5% (0.05), 10% (0.10), 25% (0.25), and 50% (0.50).
4. **Follow Intensity (4 runs):** 75%, 50%, 25%, and 0%.
5. **Linear Velocity Range (4 runs):** $[0.4, 0.6]$, $[0.2, 0.8]$, $[0.8, 1.2]$, and $[0.6, 1.4]\text{ m/s}$ (sampled per robot with seed 42).
6. **Angular Velocity Range (2 runs):** $[0.8, 1.2]$ and $[0.5, 1.5]\text{ rad/s}$ (sampled per robot with seed 42).

### Running the Sweep
* **Execute all 18 experiments (2 minutes each):**
  ```bash
  # Inside WSL Ubuntu:
  python3 run_experiments.py
  # Or via wrapper:
  ./run_experiments.sh
  # Or from Windows PowerShell / CMD:
  python run_experiments.py
  ```

* **Fast Smoke Test (e.g. 10 seconds per experiment):**
  ```bash
  python3 run_experiments.py --duration 10.0
  ```

* **Run Only a Specific Group:**
  ```bash
  python3 run_experiments.py --group noise
  python3 run_experiments.py --group robots
  python3 run_experiments.py --group linear_range
  ```

* **Run Only a Specific Experiment:**
  ```bash
  python3 run_experiments.py --only baseline
  python3 run_experiments.py --only robots_10
  ```

* **Dry-Run (Inspect generated commands without running Webots):**
  ```bash
  python3 run_experiments.py --dry-run
  ```

* **List All Configured Experiments:**
  ```bash
  python3 run_experiments.py --list
  ```

* **Compile Summary Reports from Existing Results (without re-running):**
  ```bash
  python3 run_experiments.py --summary-only
  ```

### Consolidated Output Reports
At the end of the sweep, `run_experiments.py` aggregates all individual summary JSON files in `experiment_results/sweep/` into:
- `sweep_summary.json`: Complete raw JSON dataset.
- `sweep_summary.csv`: Tabular spreadsheet format.
- `sweep_summary.md`: Markdown comparison table detailing collisions, minimum distance, polarization, milling order, NND, and control effort.

---

## 5. Metrics & Evaluation
For an in-depth explanation of all collected metrics (safety, collective order, sensor comparisons), mathematical definitions, and formulas, see [METRICS.md](METRICS.md).
