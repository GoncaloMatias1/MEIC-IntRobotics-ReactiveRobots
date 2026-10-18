# How to Launch the Arena Robots Simulation

This project runs **ROS 2 Jazzy inside WSL (Ubuntu)** while the **Webots simulation GUI runs natively on Windows**.

---

## 1. Quick Start

Run this from your **WSL Ubuntu** terminal:

```bash
cd "/mnt/d/FACULDADE/Mestrado/2o ano/Intelligent-Robotics"
source install/setup.bash
ros2 launch arena_robots arena_launch.py
```

By default, this will:
1. Automatically launch `webots.exe` on Windows with `arena.wbt`.
2. Connect the 5 robot controllers over TCP using `127.0.0.1` (WSL localhost forwarding).

---

## 2. Fixing the IP Issue (Connecting WSL to Windows)

### Why this happens
By default, `webots_ros2_driver` in WSL inspects `/etc/resolv.conf`. In Ubuntu on WSL2, `/etc/resolv.conf` contains `nameserver 10.255.255.254`. **This is WSL's internal DNS proxy, NOT the Windows host!** When controllers try to connect to `10.255.255.254:1234`, the connection fails or hangs.

### How it is fixed
`arena_launch.py` now provides the `webots_ip` parameter (defaulting to `127.0.0.1`), which overrides the faulty DNS IP.

Depending on your WSL networking setup, use one of the two options below:

### Option A: `127.0.0.1` (Default)
WSL2 automatically forwards `127.0.0.1` to Windows localhost. This is the default in `arena_launch.py`:
```bash
ros2 launch arena_robots arena_launch.py
```

### Option B: Windows Gateway IP (Virtual Ethernet)
If `127.0.0.1` does not forward on your machine, connect directly to the Windows WSL gateway IP (`10.227.159.254`):
```bash
# Dynamic command (resolves your exact Windows gateway IP automatically):
ros2 launch arena_robots arena_launch.py webots_ip:=$(ip route show default | awk '{print $3}')
```

---

## 3. Alternative: Launch with Webots Already Open on Windows

If you prefer opening Webots manually:

1. Open Webots on Windows and open `arena_robots/worlds/arena.wbt`.
2. Press **Play** in Webots.
3. In WSL, launch only the controllers (without starting a new Webots instance):
   ```bash
   ros2 launch arena_robots arena_launch.py start_webots:=false
   ```
   *(Or with the gateway IP if needed: `start_webots:=false webots_ip:=$(ip route show default | awk '{print $3}')`)*

---

## 4. Webots Settings on Windows Checklist

If controllers cannot connect to Webots, check these two settings in Webots on Windows:
1. In Webots: **Tools -> Preferences -> Network**:
   - Verify that **Extern controllers** is enabled and port is set to `1234`.
   - If connecting via the Gateway IP (Option B), ensure connections from external networks/interfaces are allowed.
2. In the world (`arena.wbt`), make sure each `TwoWheeler` has:
   ```proto
   controller "<extern>"
   ```

---

## 5. Rebuilding After Code Edits

If you modify any Python files or PROTOs, rebuild inside WSL:

```bash
cd "/mnt/d/FACULDADE/Mestrado/2o ano/Intelligent-Robotics"
colcon build --symlink-install
source install/setup.bash
```

---

## 6. Reactive Behavioral Logic (Lidar & Sonar)

Both robot types operate as **purely reactive Braitenberg-inspired agents**:
- **Zero Memory & Zero Internal State**: No maps, no pose history, no SLAM, no camera recognition, and no inter-robot wireless communication.
- **Decentralized**: Every agent acts autonomously based exclusively on its own local sensory input.

### Single Sonar Logic (`SonarTwoWheeler` / `sonar_launch.py`)
- **Forward Sonar Transducer**: Single `DistanceSensor` (`sonar_front`, type `sonar`, aperture `0.6` rad / $\approx 34^\circ$, 120 concentrated rays tilted $+17^\circ$ upward to avoid ground returns, range up to $4.0\text{ m}$).
- **Idle Circling ($d \ge 4.0\text{ m}$)**: When no obstacles or neighbours are within range, the robot drives at its intrinsic nominal speed $v_{\text{nom}}$ and curvature $\omega_{\text{idle}}$.
- **Following Zone ($1.0\text{ m} \le d < 4.0\text{ m}$)**: Smoothly adapts linear velocity proportionally to distance ($v = \max(0.15, v_{\text{nom}} \cdot (0.35 + 0.65 \cdot \text{ratio}))$) while maintaining its idle turn curvature.
- **Collision Escape ($d < 1.0\text{ m}$ / `stop_dist`)**: Decelerates to tight turning speed ($v = \max(0.08, 0.25 \cdot v_{\text{nom}})$) and steers sharply away using its intrinsic turn bias:
  $$\omega = \text{sign}(\omega_{\text{idle}}) \cdot (2.75 \cdot \omega_{\text{max}})$$

### Lidar Logic (`TwoWheeler` / `arena_launch.py`)
- **Forward Lidar**: 1D horizontal laser scan (`lidar_front`, $100^\circ$ FOV, 201 rays, range up to $4.0\text{ m}$).
- **Target Segmentation**: Clusters adjacent laser returns and checks cluster angular width against expected robot physical diameter ($2 R_{\text{robot}}$). Compact clusters are classified as neighbour robots; broad clusters are classified as arena walls.
- **Smooth Pursuit**: For neighbour robots at $d \ge 1.0\text{ m}$, steers smoothly toward the target centroid bearing $\theta$:
  $$\omega = \frac{\text{follow\_gain} \cdot v_{\text{nom}} \cdot \sin(\theta)}{d}$$
- **Obstacle Avoidance**: For compact targets at $d < 1.0\text{ m}$ or arena walls, breaks pursuit and steers away from the nearest obstacle return.

---

## 7. Running Experiments Automatically (`run_experiments.py`)

If you want to run the full experimental parameter sweep automatically rather than launching simulations manually one by one, use the automated runner script.

> [!NOTE]
> Launching individual simulations and running the automated sweep are **completely separate workflows**. You can still launch single simulations at any time using `ros2 launch arena_robots arena_launch.py [arguments...]`.

### What the Automated Runner Does
1. Sequentially launches each of the **18 experimental configurations** defined in the evaluation plan:
   - **Baseline:** 5 robots, noise = 0, $v = 0.5\text{ m/s}$, $\omega = 1.0\text{ rad/s}$, 100% follow, seed 42 (duration: 120s simulated time).
   - **Robot Densities (3 runs):** 10, 15, and 20 robots.
   - **Sensor Noise (4 runs):** 5%, 10%, 25%, 50%.
   - **Follow Intensity (4 runs):** 75%, 50%, 25%, 0%.
   - **Linear Velocity Range (4 runs):** $[0.4, 0.6]$, $[0.2, 0.8]$, $[0.8, 1.2]$, $[0.6, 1.4]\text{ m/s}$ (randomly sampled per robot with seed 42).
   - **Angular Velocity Range (2 runs):** $[0.8, 1.2]$ and $[0.5, 1.5]\text{ rad/s}$ (randomly sampled per robot with seed 42).
2. For each run, Webots opens, the simulation runs for 2 minutes (120s simulated time), the `metrics_recorder` supervisor records time-series and summary data, and Webots and ROS 2 shut down automatically.
3. Pauses for a brief 3-second cooldown between simulations to guarantee port and socket cleanup.
4. Aggregates all results into consolidated reports (`sweep_summary.md`, `sweep_summary.csv`, `sweep_summary.json`) in `experiment_results/sweep/`.

### How to Execute

#### Option 1: From WSL Ubuntu (Recommended)
```bash
cd "/mnt/d/FACULDADE/Mestrado/2o ano/Intelligent-Robotics"

# Run all 18 experiments (2 minutes each)
python3 run_experiments.py

# Or via the bash wrapper script:
./run_experiments.sh
```

#### Option 2: From Windows Terminal (PowerShell / CMD)
The runner detects Windows and automatically bridges the command into WSL2:
```powershell
cd "d:\FACULDADE\Mestrado\2o ano\Intelligent-Robotics"
python run_experiments.py
```

### Useful CLI Commands & Options

* **Fast Smoke Test (e.g. 10 seconds per run instead of 120s):**
  ```bash
  python3 run_experiments.py --duration 10.0
  ```

* **Dry-Run (Print exact commands without starting Webots):**
  ```bash
  python3 run_experiments.py --dry-run
  ```

* **Run a Specific Parameter Group:**
  ```bash
  python3 run_experiments.py --group noise          # 4 noise variations
  python3 run_experiments.py --group robots         # 10, 15, 20 robots
  python3 run_experiments.py --group follow         # 75%, 50%, 25%, 0%
  python3 run_experiments.py --group linear_range   # 4 linear velocity ranges
  python3 run_experiments.py --group angular_range  # 2 angular velocity ranges
  ```

* **Run Only a Single Experiment:**
  ```bash
  python3 run_experiments.py --only baseline
  python3 run_experiments.py --only robots_10
  ```

* **List All 18 Configured Experiments:**
  ```bash
  python3 run_experiments.py --list
  ```

* **Recompile Summary Reports from Existing Results (no simulation):**
  ```bash
  python3 run_experiments.py --summary-only
  ```
