# Arena Robots: Technical Specifications & Behaviour Architecture

This document provides a detailed technical reference for the multi-robot arena simulation, covering the physics environment, mechanical and kinematic models, sensor specifications, reactive control algorithms, and inter-node communication architecture.

---

## Table of Contents
1. [Simulation Environment & Physics](#1-simulation-environment--physics)
2. [Robot Mechanical & Kinematic Model](#2-robot-mechanical--kinematic-model)
3. [Sensory Subsystems](#3-sensory-subsystems)
   - [Lidar Sensor (TwoWheeler)](#lidar-sensor-twowheeler)
   - [Sonar Sensor (SonarTwoWheeler)](#sonar-sensor-sonartwowheeler)
4. [Reactive Behaviour Architecture](#4-reactive-behaviour-architecture)
   - [Architectural Philosophy](#architectural-philosophy)
   - [Seed-Based Parameter Heterogeneity](#seed-based-parameter-heterogeneity)
   - [Lidar Behavioral Pipeline](#lidar-behavioral-pipeline)
   - [Sonar Behavioral Pipeline](#sonar-behavioral-pipeline)
5. [Hardware-Interface & ROS 2 Architecture](#5-hardware-interface--ros-2-architecture)
6. [Ground-Truth Metrics Extraction Pipeline](#6-ground-truth-metrics-extraction-pipeline)

---

## 1. Simulation Environment & Physics

The simulation runs in **Webots R2025a** using the **Open Dynamics Engine (ODE)**.

### World Geometry
- **Arena**: Enclosed circular pen centered at world origin $(0, 0, 0)$.
- **Arena Diameter**: $20.0\text{ m}$ (Radius $R_{arena} = 10.0\text{ m}$).
- **Arena Boundary**: Segmented cylindrical walls ($H = 0.30\text{ m}$, thickness $0.05\text{ m}$) configured with solid bounding boxes and contact properties preventing penetration.
- **Initial Robot Placement**: Symmetrically distributed along a concentric circular ring ($R_{ring} = 3.0\text{ m}$).
- **Floor**: Flat horizontal plane ($z = 0$) with friction contact parameter $\mu = 0.8$.

### Coordinate Frames & Physics Constants
- **World Frame**: Webots ENU convention where $+X$ points East, $+Y$ points North, and $+Z$ points Upward.
- **Physics Timestep (`basicTimeStep`)**: $16\text{ ms}$ ($\approx 62.5\text{ Hz}$).
- **Simulation Random Seed**: Managed by `WorldInfo.randomSeed`. Setting a non-zero integer fixes contact dynamics, sensor noise, and solver iterations for 100% reproducibility.

```
                  ▲ +Y (North)
                  │
            . ─── ─── .
        .´                 `.
       /     (R_ring=3m)     \
      │     . - - - - .       │
──────┼────│─── (0,0) ──│──────┼──────► +X (East)
      │     ` - - - - ´       │
       \     Arena Boundary  /
        `.    R = 10.0 m   .´
            ` ─── ─── ´
                  │
```

---

## 2. Robot Mechanical & Kinematic Model

Both robot variants share the same differential-drive mechanical chassis.

### Physical Dimensions & Mass Distribution
- **Chassis Body**: Upright cylindrical disc (`radius = 0.10 m`, `height = 0.06 m`). Total robot radius $R_{robot} = 0.10\text{ m}$.
- **Drive Wheels**: Two motorized coaxial wheels positioned along the lateral axis ($y$-axis):
  - Wheel radius: $r = 0.05\text{ m}$ ($50\text{ mm}$).
  - Wheel thickness: $0.02\text{ m}$.
  - Track width (distance between wheels): $L = 0.18\text{ m}$ ($180\text{ mm}$).
  - Joint anchors: Left wheel at $(0, +0.09, 0)$, Right wheel at $(0, -0.09, 0)$.
- **Passive Support**: Front passive spherical caster ball (`radius = 0.02 m`) positioned at $(+0.07, 0, -0.03)$ with low-friction surface properties.
- **Actuators**: Two Webots `RotationalMotor` devices (`"left wheel motor"`, `"right wheel motor"`):
  - Control mode: Velocity control (`setPosition(inf)`).
  - Maximum angular velocity: $\omega_{motor\_max} = 20.0\text{ rad/s}$ (corresponds to max linear wheel speed $v_{wheel\_max} = r \cdot \omega = 1.0\text{ m/s}$).

### Kinematic Model (Unicycle $\longleftrightarrow$ Differential Drive)

The robot is commanded using unicycle body velocities: linear velocity $v$ (m/s along $+X$) and angular yaw rate $\omega$ (rad/s about $+Z$).

The `TwoWheelDriver` ROS 2 hardware interface converts unicycle commands into left and right wheel angular velocities $(\omega_L, \omega_R)$ using differential-drive kinematics:

$$\omega_L = \frac{v - \omega \cdot \frac{L}{2}}{r}$$

$$\omega_R = \frac{v + \omega \cdot \frac{L}{2}}{r}$$

Where:
- $r = 0.05\text{ m}$ (wheel radius)
- $L = 0.18\text{ m}$ (axle track)

Inverse kinematics (ground truth body velocity from wheel speeds):
$$v = \frac{r (\omega_R + \omega_L)}{2}, \quad \omega = \frac{r (\omega_R - \omega_L)}{L}$$

---

## 3. Sensory Subsystems

### Lidar Sensor (`TwoWheeler`)
- **Webots Device**: `Lidar` node named `"lidar_front"`.
- **Mount Position**: Forward chassis margin at $(x = +0.11\text{ m}, y = 0, z = 0)$.
- **Field of View (FOV)**: $100.0^\circ$ ($1.7453\text{ rad}$) centered symmetrically around forward axis $[-\frac{50\pi}{180}, +\frac{50\pi}{180}]$.
- **Resolution**: 201 horizontal rays across 1 vertical layer ($\approx 0.5^\circ$ angular resolution).
- **Range**: Minimum $0.05\text{ m}$, Maximum $4.00\text{ m}$.
- **Noise Model**: Zero-mean Gaussian noise parameterized by `TwoWheeler.proto` `noise` field (standard deviation in meters). Configurable via simulation parameter `sensor_noise` (default: `0.0`, none).
- **ROS 2 Output**: Published on `/<robot_name>/lidar_front` as `sensor_msgs/msg/LaserScan`.

### Sonar Sensor (`SonarTwoWheeler`)
- **Webots Device**: `DistanceSensor` node named `"sonar_front"` configured with `type "sonar"`.
- **Mount Position**: Forward chassis margin at $(x = +0.11\text{ m}, y = 0, z = +0.01\text{ m})$.
- **Cone Aperture (FOV)**: $0.60\text{ rad}$ ($\approx 34.4^\circ$).
- **Pitch Tilt**: Tilted upward by $+0.30\text{ rad}$ ($\approx 17.2^\circ$) about the lateral axis (`rotation 0 1 0 -0.30`), ensuring bottom acoustic rays travel parallel to the ground to avoid ground reflections while maximizing ray density on other robots.
- **Internal Ray Casts**: 120 densely concentrated internal acoustic rays.
- **Measurement Principle**: Returns the Euclidean distance to the *closest reflective surface* anywhere inside the acoustic cone:
  $$d = \min_{i \in \text{rays}} (d_i)$$
- **Range**: Minimum $0.05\text{ m}$, Maximum $4.00\text{ m}$.
- **Noise Model**: Gaussian noise parameterized by `SonarTwoWheeler.proto` `noise` field / `lookupTable` 3rd column (relative standard deviation). Configurable via simulation parameter `sensor_noise` (default: `0.0`, none).
- **ROS 2 Output**: Published on `/<robot_name>/sonar_front` as `sensor_msgs/msg/Range` (`field_of_view = 0.6`).

---

## 4. Reactive Behaviour Architecture

### Architectural Philosophy
The robots operate as **purely reactive Braitenberg-inspired agents**:
- **Zero memory / Zero state**: No mapping, no path planning, no pose history, and no inter-robot wireless communication.
- **Decentralized**: Every agent acts autonomously based exclusively on its own local sensory input.
- **Fast sensory-motor loop**: Commands are recalculated instantaneously on every incoming sensor message.

---

### Seed-Based Parameter Heterogeneity

To prevent artificial phase-locking and model realistic robotic diversity, each robot receives a deterministic, seed-based nominal linear speed $v_i$ and idle angular velocity $\omega_i^{idle}$.

When launching with a non-zero `seed`:
```python
rng = random.Random(seed_val * 1000 + robot_num)
v_nominal = round(rng.uniform(0.40, 0.60), 3)       # [0.40, 0.60] m/s
w_idle = round(rng.uniform(-0.50, 0.50), 3)          # [-0.50, 0.50] rad/s

# Deadband filter to guarantee non-zero circular motion when idle:
if abs(w_idle) < 0.15:
    w_idle = 0.25 if w_idle >= 0 else -0.25
```

This guarantees:
1. **Reproducibility**: Identical seeds produce bit-exact identical robot parameters.
2. **Diversity**: Robots have varying cruise speeds and circle in either clockwise or counter-clockwise directions when no neighbours are detected.

---

### Lidar Behavioral Pipeline

The Lidar controller discriminates between other robots (compact targets) and arena walls (extended surfaces).

```
   Raw 51-ray LaserScan
            │
            ▼
   Target Segmentation
   (Cluster continuous points within 12 cm range diff)
            │
            ▼
   Is Cluster Compact?
   [width ≤ 2·atan(R / (d+R)) + 3·Δθ]
     ├── YES ──► Neighbour Detected
     │             │
     │             ├── d < stop_dist (1.0m) ──► Collision Escape: ω = ± 2.75 · max_w
     │             └── d ≥ stop_dist (1.0m) ──► Smooth Pursuit:  ω = 3·v·sin(θ) / (d / 2)
     │
     └── NO  ──► Arena Wall Detected ─────────► Wall Avoidance:  ω = sign(-θ_min) · max_w
```

1. **Target Discrimination**:
   A circular robot of radius $R_{robot} = 0.10\text{ m}$ at distance $d$ subtends an angular width of:
   $$\theta_{target}(d) \approx 2 \arctan\left(\frac{R_{robot}}{d + R_{robot}}\right) + 3 \Delta\theta_{step}$$
   Clusters spanning an angle greater than $\theta_{target}$ are classified as walls, while compact clusters are classified as robots.

2. **Pursuit Dynamics**:
   For compact targets with bearing $\theta$ at $d \ge stop\_dist$, steering uses proportional curvature pursuit:
   $$\omega = \frac{3 \cdot v \cdot \sin(\theta)}{d / 2}$$

3. **Collision Avoidance**:
   When $d < stop\_dist$, the robot breaks pursuit and executes a sharp evasive turn away from the neighbour's bearing:
   $$\omega = \begin{cases} -2.75 \cdot \omega_{max} & \text{if } \theta > 0 \\ +2.75 \cdot \omega_{max} & \text{if } \theta \le 0 \end{cases}$$

---

### Sonar Behavioral Pipeline

Because a single sonar transducer returns only distance $d$ without bearing angle $\theta$, the sonar robot utilizes an **acoustic threshold state-mapping**:

```
           Sonar Distance (d)
                   │
    ┌──────────────┼──────────────┐
    ▼              ▼              ▼
d < stop_dist   stop_dist ≤ d    d ≥ detect_range
  (< 1.0 m)     < detect_range   (or no echo)
    │           (1.0m - 4.0m)             │
    ▼              ▼                      ▼
Collision       Following               Idle
 Escape           Zone                  State
ω = ±2.75·max_w  ω = w_idle          ω = w_idle
```

1. **Idle State ($d \ge detect\_range$)**:
   No reflective surface is within $4.0\text{ m}$. The robot drives at its intrinsic parameters $(v_i, \omega_i^{idle})$.

2. **Following Zone ($stop\_dist \le d < detect\_range$)**:
   A neighbour is detected ahead within the forward acoustic cone. The robot dynamically adapts its linear speed with distance ($v = \max(0.15, v_{\text{nom}} \cdot (0.35 + 0.65 \cdot \text{ratio}))$) while maintaining its idle turning curvature $\omega_i^{\text{idle}}$, aligning trajectories in the arena.

3. **Escape / Repulsion Zone ($d < stop\_dist$)**:
   An obstacle or neighbour is too close. The robot decelerates to tight turning speed ($v = \max(0.08, 0.25 \cdot v_{\text{nom}})$) and steers sharply away using its **intrinsic turning bias**:
   $$\omega = \text{sign}(\omega_i^{idle}) \cdot (2.75 \cdot \omega_{max})$$
   This causes robots to rapidly curl away from frontal obstacles without thrashing or getting stuck in symmetric deadlocks.

---

## 5. Hardware-Interface & ROS 2 Architecture

Communication between the Webots simulation engine and ROS 2 is structured as follows:

```
┌──────────────────────────────────────────────────────────────┐
│                    Webots Process (Window)                   │
│                                                              │
│  Robot Node "robot_1"                   metrics_supervisor   │
│  ├─ Device: "left wheel motor"          (Supervisor = TRUE)  │
│  ├─ Device: "right wheel motor"                              │
│  └─ Device: "lidar_front" / "sonar_front"                    │
└──────────────┬───────────────────────────────────▲───────────┘
               │ libController.so (TCP :1234)      │
┌──────────────▼───────────────────────────────────┴───────────┐
│                      ROS 2 Nodes                             │
│                                                              │
│  webots_ros2_driver (plugin)                                 │
│  ├─ Subscribes: /robot_1/cmd_vel (geometry_msgs/Twist)       │
│  └─ Publishes:  /robot_1/lidar_front (sensor_msgs/LaserScan) │
│                 /robot_1/sonar_front (sensor_msgs/Range)     │
│                                                              │
│  circle_commander                                            │
│  ├─ Computes sensory-motor reactive rules                    │
│  └─ Publishes:  /robot_1/cmd_vel                             │
│                                                              │
│  metrics_recorder (External Supervisor)                      │
│  └─ Reads: ROBOT_1 .. ROBOT_5 translation/rotation at 10 Hz  │
└──────────────────────────────────────────────────────────────┘
```

### ROS 2 Topic Interface (Per Robot)
| Topic | Type | Direction | Description |
| :--- | :--- | :---: | :--- |
| `/<name>/cmd_vel` | `geometry_msgs/msg/Twist` | Subscriber | Commanded linear $v_x$ and angular yaw rate $\omega_z$. |
| `/<name>/lidar_front` | `sensor_msgs/msg/LaserScan` | Publisher | 100° FOV laser scan returns (Lidar scenario). |
| `/<name>/sonar_front` | `sensor_msgs/msg/Range` | Publisher | Single distance cone measurement (Sonar scenario). |

---

## 6. Ground-Truth Metrics Extraction Pipeline

The `metrics_recorder` node operates independently as an external Webots Supervisor, ensuring:
- **Zero Heisenberg Effect**: Measurement nodes do not publish into robot ROS 2 topics and consume zero robot compute cycles.
- **Continuous 6-DOF Ground Truth**: Robot poses are queried directly from the simulation physics scene graph.

### Mathematical Definitions

#### 1. Polarization ($\Phi$)
Measures the degree of directional alignment among all $N$ robots:
$$\Phi(t) = \frac{1}{N} \left\| \sum_{i=1}^N \mathbf{u}_i(t) \right\|, \quad \mathbf{u}_i(t) = \begin{pmatrix} \cos \theta_i(t) \\ \sin \theta_i(t) \end{pmatrix}$$
- $\Phi \approx 1.0$: Full swarm polarization (all robots travelling in the same direction).
- $\Phi \approx 0.0$: Disordered / isotropic motion.

#### 2. Circular Milling Index ($M$)
Measures rotational vortex alignment around the group center of mass $\mathbf{r}_{cm}(t)$:
$$M(t) = \frac{1}{N} \left| \sum_{i=1}^N \frac{\mathbf{r}_i(t) - \mathbf{r}_{cm}(t)}{\|\mathbf{r}_i(t) - \mathbf{r}_{cm}(t)\|} \times \mathbf{u}_i(t) \right|$$
- $M \approx 1.0$: Coherent circular milling (robots orbiting a common center).

#### 3. Spatial Dispersion & Nearest-Neighbour Distance (NND)
For robot $i$, its nearest-neighbour distance is:
$$d_{nn, i}(t) = \min_{j \neq i} \|\mathbf{r}_i(t) - \mathbf{r}_j(t)\|$$
The recorder tracks the minimum pairwise distance $\min_{i \neq j} d_{ij}(t)$ and average NND $\frac{1}{N}\sum_{i=1}^N d_{nn,i}(t)$.

#### 4. Hysteresis Collision Tracker
- An inter-robot collision event is logged when the center-to-center distance drops below:
  $$d_{ij} < 2 \cdot R_{robot} = 0.20\text{ m}$$
- To prevent one physical impact from triggering multiple spurious collision events, the collision state remains latched until separation exceeds the hysteresis reset threshold:
  $$d_{ij} > 0.25\text{ m}$$
- Wall collisions are detected when any robot's radial position exceeds:
  $$r_i = \sqrt{x_i^2 + y_i^2} > 9.90\text{ m}$$
