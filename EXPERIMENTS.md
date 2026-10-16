# Simulation Experiments Guide

This guide details how to launch and configure multiple simulation experiments in the Webots and ROS 2 environment, covering different robot sensor types, seeds, parameter variations, concurrent simulations, and automated batch runs.

---

## 1. Available Robot Types & Launch Files

| Robot Type | Sensor Type | Key Characteristics | Launch File |
| :--- | :--- | :--- | :--- |
| **TwoWheeler** | **1D Lidar** | 51 distance beams across 100° FOV, bearing estimation, wall vs robot discrimination | `arena_launch.py` |
| **SonarTwoWheeler** | **Single Sonar** | 1 distance reading over 100° conical beam (35 rays), range up to 4m, turn-bias avoidance | `sonar_launch.py` (or `arena_sonar_launch.py`) |

Both experiments operate within the same 10-meter radius circular arena with 5 differential-drive robots.

---

## 2. Configurable Launch Parameters

You can override any parameter directly on the command line using the `parameter:=value` syntax:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `seed` | int | `0` | Pseudo-random seed for Webots simulation (`WorldInfo.randomSeed`) and initial robot velocities. `0` = non-deterministic (time-based). |
| `v_nom` | float | `0.75` | Nominal forward speed in $m/s$. |
| `stop_dist` | float | `1.0` | Safe distance threshold ($m$). When an obstacle is closer, the robot executes an evasion maneuver. |
| `detect_range` | float | `4.0` | Maximum detection range ($m$) for following neighbours. |
| `max_w` | float | `1.0` | Maximum steering angular velocity ($rad/s$). |
| `start_webots` | bool | `true` | Automatically starts the Webots GUI (`false` if Webots is already running). |
| `webots_ip` | string | `127.0.0.1` | IP address of the machine hosting the Webots instance (useful when bridging from WSL). |

---

## 3. Experiment Scenarios & Examples

### Scenario A: Comparing Sensor Types (Lidar vs Sonar)
Evaluate how spatial resolution affects following behavior and collision rates.

* **Run Lidar Robots:**
  ```bash
  ros2 launch arena_robots arena_launch.py seed:=42
  ```
* **Run Sonar Robots:**
  ```bash
  ros2 launch arena_robots sonar_launch.py seed:=42
  ```

---

### Scenario B: Reproducibility & Seed Variations
Running identical seeds guarantees identical initial conditions and repeatable experiments:

* **Trial 1 (Deterministic Seed 42):**
  ```bash
  ros2 launch arena_robots sonar_launch.py seed:=42
  ```
* **Trial 2 (Deterministic Seed 100):**
  ```bash
  ros2 launch arena_robots sonar_launch.py seed:=100
  ```
* **Trial 3 (Random / Unseeded):**
  ```bash
  ros2 launch arena_robots sonar_launch.py seed:=0
  ```

---

### Scenario C: Behavioral Tuning (Cautious vs Aggressive)

* **Cautious Fleet** (low speed, large stopping distance, high steering response):
  ```bash
  ros2 launch arena_robots sonar_launch.py v_nom:=0.40 stop_dist:=1.5 max_w:=1.5
  ```

* **Aggressive Fleet** (high speed, tight stopping distance, gentle steering):
  ```bash
  ros2 launch arena_robots sonar_launch.py v_nom:=0.90 stop_dist:=0.6 max_w:=0.8
  ```

* **Short-Range Sensor Experiment** (detect neighbours only up to 2.0 meters):
  ```bash
  ros2 launch arena_robots sonar_launch.py detect_range:=2.0 stop_dist:=0.7
  ```

---

## 4. Running Two Simulations Concurrently

When running two or more simulations simultaneously on the same network or host, you must isolate their ROS 2 traffic and Webots network ports:

1. **Isolate ROS 2 Topics (`ROS_DOMAIN_ID`):**
   Assign a different `ROS_DOMAIN_ID` to each terminal so `/robot_1/cmd_vel`, etc., do not cross-talk.
2. **Isolate Webots Communication Ports:**
   Webots uses TCP port `1234` by default. Start a second Webots instance on port `1235` using `--port=1235`.

### Step-by-Step Concurrent Launch:

#### Instance 1: Lidar Experiment (Domain 1, Port 1234)
In **Terminal 1**:
```bash
export ROS_DOMAIN_ID=1
ros2 launch arena_robots arena_launch.py seed:=10
```

#### Instance 2: Sonar Experiment (Domain 2, Port 1235)
In **Terminal 2**:
```bash
# 1. Start Webots on port 1235 with the sonar arena
webots --port=1235 src/arena_robots/worlds/arena_sonar.wbt &

# 2. Launch controllers connected to port 1235 under domain 2
export ROS_DOMAIN_ID=2
export WEBOTS_PORT=1235
ros2 launch arena_robots sonar_launch.py start_webots:=false seed:=20
```

---

## 5. Automated Multi-Trial Batch Scripts

For systematic evaluation across multiple seeds or parameter configurations, use automated runner scripts:

### Bash Script (WSL / Linux)
Save as `run_experiments.sh`:
```bash
#!/usr/bin/env bash
set -e

SEEDS=(10 42 100 256)
ROBOT_TYPES=("arena_launch.py" "sonar_launch.py")
DURATION=60  # seconds per experiment

for LAUNCH_FILE in "${ROBOT_TYPES[@]}"; do
  for SEED in "${SEEDS[@]}"; do
    echo "================================================="
    echo "Running $LAUNCH_FILE with seed $SEED for ${DURATION}s..."
    echo "================================================="

    # Launch in background
    ros2 launch arena_robots "$LAUNCH_FILE" seed:="$SEED" &
    PID=$!

    # Run for specified duration
    sleep "$DURATION"

    # Stop current run
    kill -SIGINT "$PID" 2>/dev/null || true
    sleep 3
  done
done

echo "All experiment trials completed."
```

### PowerShell Script (Windows)
Save as `run_experiments.ps1`:
```powershell
$seeds = @(10, 42, 100, 256)
$launchFiles = @("arena_launch.py", "sonar_launch.py")
$duration = 60

foreach ($launchFile in $launchFiles) {
    foreach ($seed in $seeds) {
        Write-Host "Starting $launchFile with seed $seed for $duration seconds..." -ForegroundColor Cyan
        $job = Start-Job -ScriptBlock {
            param($lf, $s)
            ros2 launch arena_robots $lf "seed:=$s"
        } -ArgumentList $launchFile, $seed

        Start-Sleep -Seconds $duration
        Stop-Job $job
        Remove-Job $job
        Start-Sleep -Seconds 3
    }
}
Write-Host "Batch experiments finished." -ForegroundColor Green
```

---

## 6. Metrics & Evaluation
For an explanation of what metrics to collect from these experiments (safety, collective order, sensor comparisons) and how to log them, see [METRICS.md](METRICS.md).
