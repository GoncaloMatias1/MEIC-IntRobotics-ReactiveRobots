# Experiment Metrics & Evaluation Guide

This document outlines key performance indicators (KPIs) and quantitative metrics suitable for evaluating collective multi-robot experiments in the circular arena, comparing sensor modalities (**Lidar vs Sonar**), evaluating seed-based robustness, and measuring collective order. It also details practical methodologies for logging and computing these metrics.

---

## 1. Safety & Collision Metrics

Because both robot variants operate in a shared, confined space using purely reactive controllers, safety and collision avoidance are primary metrics.

### 1.1 Collision Count ($N_{\text{coll}}$)
- **Definition:** Total number of collision events during a trial.
  - **Inter-robot collisions:** When distance between two robot centers $d_{ij} < 2 \cdot R_{\text{robot}}$ ($< 0.20\text{ m}$).
  - **Wall collisions:** When distance from arena center $r_i > R_{\text{arena}} - R_{\text{robot}}$ ($> 9.90\text{ m}$).
- **Why it matters:** Direct measure of safety. Helps evaluate if a single sonar's 100° beam without angular resolution leads to more collisions than multi-beam Lidar with bearing estimation.

### 1.2 Minimum Inter-Robot Distance ($d_{\min}$)
$$\min_{i \ne j, t} \|\mathbf{p}_i(t) - \mathbf{p}_j(t)\|$$
- **Definition:** The closest any two robots ever came to each other throughout the simulation.
- **Safety Margin:** Distance below the nominal threshold (`stop_dist = 1.0 m`).

### 1.3 Time in Danger Zone ($T_{\text{danger}}$)
$$T_{\text{danger}} = \sum_{i \ne j} \int_0^T \mathbb{I}\left(\|\mathbf{p}_i(t) - \mathbf{p}_j(t)\| < d_{\text{safe}}\right) dt$$
- **Definition:** Percentage or total seconds that robots spend within an unsafe proximity ($d_{\text{safe}} \le 0.5\text{ m}$).
- **Why it matters:** Differentiates between robots that quickly escape danger vs those that linger in close proximity.

---

## 2. Collective Motion & Spatial Order Metrics

These metrics quantify whether emergent collective behavior (flocking, milling, platooning) occurs in the arena.

### 2.1 Polarization / Directional Alignment ($\Phi$)
$$\Phi(t) = \frac{1}{N} \left\| \sum_{i=1}^N \frac{\mathbf{v}_i(t)}{\|\mathbf{v}_i(t)\|} \right\| \in [0, 1]$$
- **$\Phi \approx 1$:** All robots are travelling in the exact same heading direction (high alignment).
- **$\Phi \approx 0$:** Disordered or isotropic motion (robots moving in opposing or random directions).

### 2.2 Milling / Rotational Order Parameter ($M$)
Because the arena is circular, robots naturally tend to orbit around the center $(0,0)$:
$$M(t) = \frac{1}{N} \left| \sum_{i=1}^N \frac{\mathbf{p}_i(t) \times \mathbf{v}_i(t)}{\|\mathbf{p}_i(t)\| \|\mathbf{v}_i(t)\|} \right| \in [0, 1]$$
- **$M \approx 1$:** Coherent vortex / milling formation (all robots circulating in the same rotational sense: clockwise or counter-clockwise).
- **$M \approx 0$:** No circular synchronization (head-on encounters, chaos).

### 2.3 Group Cohesion & Dispersion
- **Mean Nearest-Neighbour Distance (NND):**
  $$\overline{\text{NND}}(t) = \frac{1}{N} \sum_{i=1}^N \min_{j \ne i} \|\mathbf{p}_i(t) - \mathbf{p}_j(t)\|$$
- **Variance of NND:** A small variance indicates an evenly spaced convoy or ring formation; high variance indicates fragmentation or clumping.

---

## 3. Sensor & Control Performance Metrics (Lidar vs Sonar)

Evaluating the difference between having 51 angular beams (Lidar) vs 1 scalar distance over a 100° cone (Sonar):

### 3.1 Control Smoothness & Effort (Jitter / Oscillation)
$$J = \frac{1}{T} \int_0^T |\dot{\omega}(t)| dt \quad \text{or} \quad E_{\omega} = \frac{1}{T} \int_0^T \omega(t)^2 dt$$
- **Hypothesis:** Without bearing information, sonar robots may exhibit more sudden escape maneuvers and steering oscillations, resulting in higher control effort $E_{\omega}$ compared to smooth lidar following.

### 3.2 Time in Idle vs Reactive State
- Percentage of simulation time spent in:
  - **Idle State:** Moving at nominal velocity and idle turning angle ($d \ge \text{detect\_range}$).
  - **Following State:** Following a neighbour ($d_{\text{stop}} \le d < d_{\text{detect}}$).
  - **Evasion State:** Escaping an obstacle ($d < d_{\text{stop}}$).

### 3.3 Wall Avoidance vs Neighbour Interaction Ratio
- For Sonar: Ratio of times the robot reacted to the arena wall vs another robot.
- Lidar can filter out wall returns using scan width checks (`find_compact_target`), whereas a single sonar cannot distinguish between a wall and a robot return.

---

## 4. Arena Space Utilization & Coverage

### 4.1 Radial Distribution Profile
Histogram of robot radial positions $r_i(t) = \sqrt{x_i^2 + y_i^2}$ over time:
- Do robots stay in a stable circular annulus (e.g. $r \approx 3\text{ m}$ to $5\text{ m}$)?
- Do they migrate outward towards the arena boundary ($r \to 10\text{ m}$) or concentrate inward?

### 4.2 Trajectory Entropy / Spatial Coverage
- Discretize the $20\text{m} \times 20\text{m}$ arena floor into a grid ($0.5\text{m} \times 0.5\text{m}$ bins).
- Count occupancy over time to measure arena utilization and check for dead spots or entrapment zones.

---

## 5. Automated Supervisor Collection (Implemented)

The system includes an automated, non-intrusive **Webots Supervisor node** (`metrics_recorder`) that collects ground-truth metrics automatically during any simulation run without altering or loading any code onto the robots.

### How It Works:
1. **Zero Robot Intrusion:** An invisible supervisor entity (`metrics_supervisor`) is present in the world. It queries Webots internal physics for ground truth $(x, y, z)$ and $(v_x, v_y, \omega_z)$ for each robot at $10\text{ Hz}$.
2. **Warmup Period:** An initial warmup phase (default: $5.0\text{ s}$) allows robots to settle and accelerate to their nominal speeds. The transient spawn effects are recorded in the time-series but excluded from the final statistical summary so they do not contaminate the evaluation.
3. **Timed Duration & Optional Automatic Shutdown:** The experiment runs for a specified duration (default: $60.0\text{ s}$). Once the time expires, it automatically computes aggregate summary statistics and writes out a time-series CSV and JSON report. If `auto_shutdown:=true`, it cleanly terminates Webots and the launch process.

### Launch Parameters:
- `record_metrics`: Enable/disable metrics logging (default: `true`).
- `duration`: Experiment duration in seconds (default: `60.0`). Set to `0` for indefinite.
- `warmup`: Warmup / transient stabilization time in seconds (default: `5.0`).
- `results_dir`: Target directory for output files (default: `experiment_results`).
- `sensor_noise`: Standard deviation of Gaussian sensor noise added in Webots (default: `0.0`, none).
- `auto_shutdown`: Automatically shut down simulation when duration finishes (default: `false`).

### Example Command:
```bash
ros2 launch arena_robots sonar_launch.py seed:=42 duration:=60.0 warmup:=5.0 sensor_noise:=0.02 auto_shutdown:=true
```

### Output Files Produced:
Upon experiment completion, files are automatically generated in `experiment_results/`:
1. **`summary_<experiment>_<timestamp>.json`:** High-level summary containing total collisions, minimum inter-robot distance, mean milling order, mean polarization, danger zone time percentage, control effort, and experiment configuration parameters (`n_robots`, `seed`, `sensor_noise`, `follow_intensity`, `linear_param`, `angular_param`).
2. **`timeseries_<experiment>_<timestamp>.csv`:** High-resolution time-series ($10\text{ Hz}$) recording instantaneous pairwise distances, fleet alignment, rotational momentum, and per-robot coordinates.

When running the automated parameter sweep via `run_experiments.py`, all runs are saved into `experiment_results/sweep/` and consolidated into:
- **`sweep_summary.md`**: Markdown comparison table across all 18 parameter variations.
- **`sweep_summary.csv`**: Full tabular CSV dataset.
- **`sweep_summary.json`**: Consolidated JSON dataset.

---

## 6. Suggested Summary Comparison Table

When evaluating sweeps across parameter configurations or sensor types, summarize the results using a comparison table:

| Metric | Lidar (Reference Baseline) | Sonar (Single Sensor) | Interpretation |
| :--- | :--- | :--- | :--- |
| **Collision Count ($N_{\text{coll}}$)** | e.g. $0.0 \pm 0.0$ | e.g. $1.4 \pm 0.8$ | Safety comparison |
| **Minimum Distance ($d_{\min}$)** | e.g. $0.62\text{ m}$ | e.g. $0.38\text{ m}$ | Proximity margin |
| **Polarization ($\Phi$)** | e.g. $0.85 \pm 0.04$ | e.g. $0.68 \pm 0.12$ | Heading alignment |
| **Milling Order ($M$)** | e.g. $0.78 \pm 0.09$ | e.g. $0.52 \pm 0.15$ | Collective rotational coordination |
| **Control Effort ($E_{\omega}$)** | e.g. $0.41\text{ rad}^2/\text{s}^2$ | e.g. $0.93\text{ rad}^2/\text{s}^2$ | Steering smoothness |
| **Time in Danger Zone ($T_{\text{danger}}$)**| e.g. $1.2\%$ | e.g. $4.8\%$ | Exposure to collision risk |
