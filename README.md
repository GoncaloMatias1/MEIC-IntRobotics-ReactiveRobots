# Intelligent-Robotics

Simulation experiments for reactive differential-drive robots in a circular arena using Webots and ROS 2.

## Experiment Scenarios

### 1. Lidar Experiment (Default)
Each robot uses one front-facing Webots Lidar with a 100-degree field of view. The Lidar is mounted just beyond the chassis to avoid detecting the robot itself. The controller reads the Lidar's ROS `LaserScan` directly and uses its per-sample angle metadata to steer toward a detected neighbour. Wide scan clusters, such as the arena wall, are treated as obstacles rather than neighbours. The robots follow compact returns in range and steer away when getting too close.

**Launch command:**
```bash
ros2 launch arena_robots arena_launch.py
```
Optional seed:
```bash
ros2 launch arena_robots arena_launch.py seed:=42
```

---

### 2. Single Sonar Experiment (Alternative)
Each robot (`SonarTwoWheeler`) is equipped with a single ultrasonic/sonar sensor (`DistanceSensor` of type `sonar` with a 0.6 rad / $\approx 34^\circ$ aperture, 120 concentrated rays tilted $+17^\circ$ upward, and 4.0 m range). The sensor publishes `sensor_msgs/msg/Range` to `sonar_front`. The reactive commander detects neighbours within the 4.0 m cone and steers away using each robot's turn bias whenever distances drop below the safe distance threshold (`stop_dist`), maintaining continuous circular following in the arena.

**Launch commands:**
```bash
ros2 launch arena_robots arena_sonar_launch.py
```
or simply:
```bash
ros2 launch arena_robots sonar_launch.py
```

#### Launch Parameters
Both launch files support easy-to-use launch arguments:
- `seed`: Random seed for Webots simulation (`WorldInfo.randomSeed`) and reproducible driver initial velocities (default: `0` for unseeded / time-based). Example: `seed:=42`.
- `sensor_noise`: Standard deviation of Gaussian sensor noise added in Webots (default: `0.0` for none / ideal). Example: `sensor_noise:=0.10`.
- `linear`: Identical nominal linear speed in m/s for all robots (e.g. `linear:=0.5`).
- `angular`: Identical nominal angular speed in rad/s for all robots (e.g. `angular:=1.0`).
- `linear_range`: Sample linear velocity per robot uniformly from range using seed (e.g. `linear_range:="[0.4, 0.6]"`).
- `angular_range`: Sample angular velocity per robot uniformly from range using seed (e.g. `angular_range:="[0.8, 1.2]"`).
- `follow_intensity`: Follow intensity factor between 0.0 and 1.0 or percentage (e.g. `follow_intensity:=0.75`).
- `experiment_name`: Custom experiment name prefix for logged output files.
- `start_webots`: Set `true` to launch Webots automatically, or `false` if Webots is already open (default: `true`).
- `webots_ip`: IP address of the machine running Webots (default: `127.0.0.1`).
- `v_nom`: Nominal linear speed in m/s (default: `0.75`, fallback when linear not specified).
- `stop_dist`: Minimum safe distance / escape threshold in meters (default: `1.0`).
- `detect_range`: Maximum detection range in meters (default: `4.0`).
- `max_w`: Maximum angular speed in rad/s (default: `1.0`).
- `n_robots`: Number of robots (default: `5`, dynamically spawned in 3m ring).
- `duration`: Simulation experiment duration in seconds (default: `60.0`). Set to `0` for indefinite.
- `warmup`: Warmup stabilization period in seconds (default: `5.0`).
- `record_metrics`: Whether to automatically collect experiment metrics (default: `true`).
- `auto_shutdown`: Automatically shut down simulation when metrics recording completes (default: `false`).

Example with custom parameters:
```bash
ros2 launch arena_robots arena_launch.py seed:=42 linear_range:="[0.4, 0.6]" angular:=1.0 follow_intensity:=0.75
```

---

### 3. Automated Parameter Sweep (`run_experiments.py`)
To automate systematic sweeps across all 18 parameter variations (Baseline + Robot counts [10, 15, 20] + Sensor noise [5%, 10%, 25%, 50%] + Follow intensity [75%, 50%, 25%, 0%] + Linear velocity ranges + Angular velocity ranges), run the separate automated runner:

```bash
# Execute full suite of 18 experiments (2 minutes each)
python3 run_experiments.py

# Or run a quick smoke test (10s per experiment)
python3 run_experiments.py --duration 10.0

# Or dry-run to view generated commands
python3 run_experiments.py --dry-run
```

For more detailed guides, comparative scenarios, running simulations concurrently, and automated multi-run batch scripts, see [EXPERIMENTS.md](EXPERIMENTS.md).

For a complete beginner-to-advanced walkthrough on launching simulations and recording metrics, see [TUTORIAL.md](TUTORIAL.md).

For in-depth mathematical models, kinematic derivations, sensor specifications, and reactive behaviour rules, see [TECHNICAL_DETAILS.md](TECHNICAL_DETAILS.md).

To see what metrics are computed and how to log and analyze experiment outcomes, see [METRICS.md](METRICS.md).