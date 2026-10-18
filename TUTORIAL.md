# Arena Robots Simulation: Execution, Launch Flow & Metrics Tutorial

This tutorial provides a complete, step-by-step walkthrough for building, launching, and recording quantitative metrics from the multi-robot arena simulations.

---

## Table of Contents
1. [Architecture Overview](#1-architecture-overview)
2. [Prerequisites & Environment Setup](#2-prerequisites--environment-setup)
3. [Building the Workspace](#3-building-the-workspace)
4. [Simulation Launch Flow](#4-simulation-launch-flow)
   - [Lidar Experiment Launch](#lidar-experiment-launch)
   - [Sonar Experiment Launch](#sonar-experiment-launch)
   - [Launch Arguments Reference](#launch-arguments-reference)
5. [Automated Metrics Collection](#5-automated-metrics-collection)
   - [How It Works (Non-Intrusive Supervisor)](#how-it-works-non-intrusive-supervisor)
   - [Running a Timed Experiment](#running-a-timed-experiment)
   - [Inspecting the Generated Results](#inspecting-the-generated-results)
6. [Automated Parameter Sweep & Batch Experiments (`run_experiments.py`)](#6-automated-parameter-sweep--batch-experiments-run_experimentspy)
7. [Analyzing & Plotting Results](#7-analyzing--plotting-results)
8. [Troubleshooting & FAQs](#8-troubleshooting--faqs)

---

## 1. Architecture Overview

The simulation environment is divided into two cooperating layers:

```
┌─────────────────────────────────────────────────────────────┐
│                 Webots Simulation Engine                    │
│   • Physics (ODE, 16 ms timestep)                           │
│   • Circular Arena (20.0 m diameter, 10.0 m radius)         │
│   • 5 Differential-Drive Robots (3.0 m spawn ring)          │
│   • Invisible Supervisor Node ("metrics_supervisor")        │
└──────────────┬──────────────────────────────▲───────────────┘
               │ TCP (Webots controller protocol, default port 1234)
┌──────────────▼──────────────────────────────┴───────────────┐
│                       ROS 2 Stack                           │
│   • webots_ros2_driver (Hardware interface plugin)          │
│   • circle_commander nodes (Reactive sensory-motor logic)   │
│   • metrics_recorder node (External Webots Supervisor)      │
└─────────────────────────────────────────────────────────────┘
```

> [!NOTE]
> On Windows + WSL2 setups, Webots runs natively on Windows for full hardware GPU acceleration, while ROS 2 runs inside Ubuntu (WSL2). Communication happens transparently over TCP via localhost (`127.0.0.1`).

---

## 2. Prerequisites & Environment Setup

### Prerequisites
- **ROS 2 Jazzy** (installed in Ubuntu / WSL2)
- **Webots R2025a** (installed on Windows or Linux)
- Python dependencies: `numpy`, `pytest`, `flake8`

### Setting Environment Variables
Ensure Webots libraries and ROS 2 environment are sourced in your terminal:

```bash
# In your WSL / Linux terminal:
source /opt/ros/jazzy/setup.bash

# Ensure Webots Python controller bindings can load:
export WEBOTS_HOME=/usr/local/webots   # or your Webots installation path
```

---

## 3. Building the Workspace

From the root of the repository:

```bash
cd "/mnt/d/FACULDADE/Mestrado/2o ano/Intelligent-Robotics"

# Build all packages with symlinks so Python edits take effect immediately
colcon build --symlink-install

# Source the workspace overlay
source install/setup.bash
```

To verify the test suite:
```bash
colcon test --packages-select arena_robots
colcon test-result --verbose
```

---

## 4. Simulation Launch Flow

The repository provides two primary experiment scenarios:
1. **Lidar Experiment**: Robots equip a 100° FOV front laser scanner with target segmentation.
2. **Sonar Experiment**: Robots equip a single front ultrasonic sensor (0.6 rad / ~34° cone, 120 rays tilted +17° upward).

### Lidar Experiment Launch
```bash
ros2 launch arena_robots arena_launch.py
```

### Sonar Experiment Launch
You can use either the full name or the convenient alias:
```bash
ros2 launch arena_robots arena_sonar_launch.py
# or
ros2 launch arena_robots sonar_launch.py
```

---

### Launch Arguments Reference

Both launch files share the same command-line arguments:

| Argument | Type | Default | Description |
| :--- | :---: | :---: | :--- |
| `seed` | `int` | `0` | Random seed for physics world (`randomSeed`) and deterministic robot velocities. `0` = unseeded (random). |
| `sensor_noise` | `float` | `0.0` | Standard deviation of Gaussian sensor noise added in Webots (default: `0.0`, none / ideal). |
| `linear` | `float` | `''` | Identical nominal linear speed in m/s for all robots (e.g. `0.5`). |
| `angular` | `float` | `''` | Identical nominal angular speed in rad/s for all robots (e.g. `1.0`). |
| `linear_range` | `str` | `''` | Range `"[min, max]"` to sample linear speed per robot based on seed (e.g. `"[0.4, 0.6]"`). |
| `angular_range` | `str` | `''` | Range `"[min, max]"` to sample angular speed per robot based on seed (e.g. `"[0.8, 1.2]"`). |
| `follow_intensity` | `float/str` | `1.0` | Follow intensity factor ($0.0$ to $1.0$ or percentage e.g. `0.75` / `75%`). |
| `experiment_name` | `str` | `''` | Custom experiment prefix name for output files. |
| `record_metrics` | `bool` | `true` | When `true`, launches the `metrics_recorder` supervisor node. |
| `duration` | `float` | `60.0` | Experiment duration in seconds. Set `<= 0` to run indefinitely. |
| `warmup` | `float` | `5.0` | Initial transient discard period (seconds) before aggregate stats are computed. |
| `results_dir` | `str` | `experiment_results` | Directory where CSV and JSON result files are stored. |
| `auto_shutdown` | `bool` | `false` | When `true`, automatically shuts down the simulation once duration completes. |
| `start_webots` | `bool` | `true` | Launch Webots automatically (`true`) or connect to an already running Webots instance (`false`). |
| `webots_ip` | `str` | `127.0.0.1` | IP address of the machine running Webots. |
| `n_robots` | `int` | `5` | Number of robots in the arena (dynamically spawned along the 3m ring). |
| `v_nom` | `float` | `0.75` | Default nominal forward velocity (m/s) if not overridden by robot seed or linear. |
| `stop_dist` | `float` | `1.0` | Safe distance threshold (m) below which robots perform collision avoidance. |
| `detect_range` | `float` | `4.0` | Maximum sensor detection distance (m). |
| `max_w` | `float` | `1.0` | Maximum angular velocity scaling (rad/s). |

#### Example: Running with Custom Seed, Sensor Noise, and Safe Distance
```bash
ros2 launch arena_robots arena_launch.py seed:=42 linear_range:="[0.4, 0.6]" angular:=1.0 follow_intensity:=0.75
```

---

## 5. Automated Metrics Collection

### How It Works (Non-Intrusive Supervisor)
Rather than placing recording nodes or instrumentation topics inside the robot controllers (which would change their timing and architecture), metrics are collected via a dedicated **Webots Supervisor**:

1. An invisible node (`metrics_supervisor`) is present in the `.wbt` world file.
2. The `metrics_recorder` ROS 2 node binds to this supervisor via the external controller interface.
3. Every **100 ms (10 Hz)**, the supervisor reads the ground-truth translations, rotations, and linear velocities of all 5 robots (`ROBOT_1` .. `ROBOT_5`).
4. The node computes:
   - **Polarization ($\Phi$)**: Collective alignment order parameter.
   - **Milling Index ($M$)**: Collective rotation / vortex order parameter.
   - **Inter-robot distances**: Minimum, mean, and Nearest-Neighbour Distances (NND).
   - **Collision counts**: Hysteresis-filtered inter-robot collisions ($< 0.20\text{ m}$) and arena wall contacts ($r > 9.90\text{ m}$).
5. Once simulation elapsed time reaches `duration`, the recorder:
   - Aggregates statistical metrics (filtering out the initial `warmup` period).
   - Writes `timeseries_*.csv` and `summary_*.json` into `results_dir`.
   - Optionally triggers clean simulation quit if `auto_shutdown:=true`.

---

### Running a Timed Experiment

To run a 30-second automated benchmark with 5 seconds warmup:

```bash
ros2 launch arena_robots sonar_launch.py \
    seed:=101 \
    duration:=30.0 \
    warmup:=5.0 \
    results_dir:=my_benchmark
```

During execution, the console displays live status:
```
[metrics_recorder]: MetricsRecorder initialized. Target duration: 30.0s, Warmup: 5.0s, Output: my_benchmark
[metrics_recorder]: [t=10.0s / 30.0s] Pol=0.842, Mill=0.210, MinDist=0.512m, RobotCollisions=0, WallCollisions=0
[metrics_recorder]: [t=20.0s / 30.0s] Pol=0.915, Mill=0.188, MinDist=0.480m, RobotCollisions=0, WallCollisions=0
[metrics_recorder]: Reached target duration (30.0s). Saving metrics and shutting down...
[metrics_recorder]: Successfully saved summary JSON: my_benchmark/summary_sonar_seed101_20261016_112000.json
[metrics_recorder]: Successfully saved time-series CSV: my_benchmark/timeseries_sonar_seed101_20261016_112000.csv
```

---

### Inspecting the Generated Results

The `results_dir` directory will contain two files per run:

#### 1. Summary JSON (`summary_*.json`)
Contains experiment configuration and post-warmup summary statistics:
```json
{
  "experiment_name": "sonar_seed_101",
  "timestamp": "20261018_102000",
  "total_samples": 250,
  "sensor_noise": 0.0,
  "evaluation_duration_sec": 25.0,
  "warmup_duration_sec": 5.0,
  "total_robot_collisions": 0,
  "total_wall_collisions": 0,
  "min_distance_overall": 0.3842,
  "time_in_danger_percent": 0.0,
  "mean_polarization": 0.8841,
  "std_polarization": 0.0523,
  "mean_milling_order": 0.1945,
  "std_milling_order": 0.0812,
  "mean_nearest_neighbour_distance": 0.8152,
  "std_nearest_neighbour_distance": 0.0421,
  "mean_control_effort": 0.4120,
  "mean_speed": 0.5124
}
```

#### 2. Time-Series CSV (`timeseries_*.csv`)
Contains raw time-series data at 10 Hz for each sample:
```csv
sim_time,elapsed,is_warmup,min_distance,mean_nnd,polarization,milling_order,mean_speed,control_effort,in_danger,new_robot_collisions,new_wall_collisions,total_robot_collisions,total_wall_collisions,r1_x,r1_y,r1_speed,r2_x,r2_y,r2_speed,...
0.100,0.100,True,0.6500,0.8200,0.3120,0.1200,0.5020,0.0625,0,0,0,0,0,3.000,0.000,0.502,...
...
```

---

## 6. Automated Parameter Sweep & Batch Experiments (`run_experiments.py`)

Instead of manually running 18 simulations and recording results one by one, the repository provides an automated parameter sweep runner (`run_experiments.py` and `run_experiments.sh`).

> [!TIP]
> Individual simulation launching and automated parameter sweeping are **completely decoupled**:
> - Use `ros2 launch arena_robots arena_launch.py [args...]` whenever you want to test a single hypothesis or visualize a run in the Webots GUI.
> - Use `python3 run_experiments.py [flags...]` when you want to execute a reproducible multi-factor parameter sweep across all configurations.

### Experimental Design (18 Runs Total)
The suite evaluates collective aggregation and flocking behavior across one-factor-at-a-time variations relative to the baseline:
1. **Baseline (1 run):** 5 robots, no sensor noise, identical speeds ($v = 0.5\text{ m/s}$, $\omega = 1.0\text{ rad/s}$), maximum follow intensity (100%), seed 42 (duration: 120s simulated time).
2. **Robot Densities (3 runs):** $N = 10, 15, 20$ robots (evaluating density effects on mutual detection).
3. **Sensor Noise (4 runs):** 5%, 10%, 25%, and 50% Gaussian sensor noise (evaluating robustness).
4. **Follow Intensity (4 runs):** 75%, 50%, 25%, and 0% (scaling pursuit steering gain).
5. **Linear Velocity Ranges (4 runs):** $[0.4, 0.6]$, $[0.2, 0.8]$, $[0.8, 1.2]$, and $[0.6, 1.4]\text{ m/s}$ (randomly sampled per robot with seed 42).
6. **Angular Velocity Ranges (2 runs):** $[0.8, 1.2]$ and $[0.5, 1.5]\text{ rad/s}$ (randomly sampled per robot with seed 42).

### Running the Full Sweep
From your WSL terminal:
```bash
cd "/mnt/d/FACULDADE/Mestrado/2o ano/Intelligent-Robotics"
python3 run_experiments.py
# Or use the shell shortcut:
./run_experiments.sh
```

Or from Windows PowerShell / CMD:
```powershell
python run_experiments.py
```

### Fast Smoke Testing & Filtering Options
```bash
# Run a quick 10-second test across all runs to verify setup
python3 run_experiments.py --duration 10.0

# Print all generated commands without opening Webots
python3 run_experiments.py --dry-run

# Run only a specific group of experiments
python3 run_experiments.py --group noise
python3 run_experiments.py --group robots
python3 run_experiments.py --group linear_range

# Run a single experiment
python3 run_experiments.py --only baseline
python3 run_experiments.py --only robots_15

# View list of all 18 configured experiment IDs
python3 run_experiments.py --list
```

### Consolidated Output Reports
At the end of the sweep, the runner inspects `experiment_results/sweep/` and automatically compiles three summary files:
1. **`sweep_summary.md`**: Clean Markdown comparison table with columns for Collisions, Min Distance, Polarization ($\Phi$), Milling Index ($M$), NND, Time in Danger %, and Control Effort.
2. **`sweep_summary.csv`**: Full tabular CSV dataset suitable for analysis in Pandas, Excel, or R.
3. **`sweep_summary.json`**: Structured JSON data for programmatic pipelines.

To re-generate or view the summary reports at any time from already completed runs:
```bash
python3 run_experiments.py --summary-only
```

---

## 7. Analyzing & Plotting Results

You can plot the time-series trajectory using standard Python scripts. For example, create `plot_run.py`:

```python
import pandas as pd
import matplotlib.pyplot as plt
import glob

# Load the most recent CSV
files = glob.glob("experiment_results/timeseries_*.csv")
latest_csv = max(files, key=lambda f: f)

df = pd.read_csv(latest_csv)

fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)

# Plot Polarization & Milling Order
ax1.plot(df["sim_time"], df["polarization"], label="Polarization (Φ)", color="navy", lw=2)
ax1.plot(df["sim_time"], df["milling_order"], label="Milling Order (M)", color="darkorange", lw=1.5, ls="--")
ax1.axvline(x=5.0, color="gray", linestyle=":", label="Warmup End (5s)")
ax1.set_ylabel("Order Parameter [0, 1]")
ax1.set_ylim(-0.05, 1.05)
ax1.legend(loc="upper left")
ax1.grid(True, alpha=0.3)
ax1.set_title("Flocking & Swarm Order Metrics Over Time")

# Plot Inter-Robot Distances
ax2.plot(df["sim_time"], df["min_distance"], label="Min Distance (m)", color="crimson")
ax2.plot(df["sim_time"], df["mean_nnd"], label="Mean NND (m)", color="forestgreen")
ax2.axhline(y=0.20, color="black", linestyle="--", label="Collision Threshold (0.2m)")
ax2.set_xlabel("Simulation Time (s)")
ax2.set_ylabel("Distance (m)")
ax2.legend(loc="upper left")
ax2.grid(True, alpha=0.3)

plt.tight_layout()
plt.savefig("experiment_results/run_plot.png", dpi=150)
print("Saved plot to experiment_results/run_plot.png")
```

---

## 8. Troubleshooting & FAQs

### Q1: Controllers fail to connect to Webots on Windows
- **Cause**: By default on WSL2, `/etc/resolv.conf` points to WSL's internal DNS proxy (`10.255.255.254`), not Windows localhost.
- **Fix**: The launch files pass `webots_ip:=127.0.0.1` by default. If your WSL networking does not forward localhost, specify the Windows WSL gateway IP dynamically:
  ```bash
  ros2 launch arena_robots sonar_launch.py webots_ip:=$(ip route show default | awk '{print $3}')
  ```

### Q2: How do I run simulations faster than real-time?
In the Webots GUI window, click the **Fast-Forward (Run)** button instead of Play, or press `Ctrl + 3`. Webots will compute physics as fast as your CPU allows without waiting for real-time synchronization.

### Q3: How do I launch Webots manually?
1. Open Webots on Windows.
2. Load `arena_robots/worlds/arena_sonar.wbt`.
3. Press Play in Webots.
4. In WSL, launch with `start_webots:=false`:
   ```bash
   ros2 launch arena_robots sonar_launch.py start_webots:=false
   ```
