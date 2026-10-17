# Intelligent-Robotics

Simulation experiments for reactive differential-drive robots in a circular arena using Webots and ROS 2.

## Experiment Scenarios

### 1. Lidar Experiment (Default)
Each robot uses one front-facing Webots Lidar with a 100-degree field of view and 51 distance samples. The Lidar is mounted just beyond the chassis to avoid detecting the robot itself. The controller reads the Lidar's ROS `LaserScan` directly and uses its per-sample angle metadata to steer toward a detected neighbour. Wide scan clusters, such as the arena wall, are treated as obstacles rather than neighbours. The robots follow compact returns in range and steer away when getting too close.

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
Each robot (`SonarTwoWheeler`) is equipped with a single ultrasonic/sonar sensor (`DistanceSensor` of type `sonar` with a 100° FOV / 1.7453 rad aperture and 4.0 m range). The sensor publishes `sensor_msgs/msg/Range` to `sonar_front`. The reactive commander detects neighbours within the 4.0 m cone and steers away using each robot's turn bias whenever distances drop below the safe distance threshold (`stop_dist`), maintaining continuous circular following in the arena.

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
- `start_webots`: Set `true` to launch Webots automatically, or `false` if Webots is already open (default: `true`).
- `webots_ip`: IP address of the machine running Webots (default: `127.0.0.1`).
- `v_nom`: Nominal linear speed in m/s (default: `0.75`).
- `stop_dist`: Minimum safe distance / escape threshold in meters (default: `1.0`).
- `detect_range`: Maximum detection range in meters (default: `4.0`).
- `max_w`: Maximum angular speed in rad/s (default: `1.0`).
- `n_robots`: Number of robots (default: `5`).

Example with custom parameters:
```bash
ros2 launch arena_robots arena_sonar_launch.py seed:=123 v_nom:=0.6 stop_dist:=0.8
```

For more detailed guides, comparative scenarios, running simulations concurrently, and automated multi-run batch scripts, see [EXPERIMENTS.md](EXPERIMENTS.md).

For a complete beginner-to-advanced walkthrough on launching simulations and recording metrics, see [TUTORIAL.md](TUTORIAL.md).

For in-depth mathematical models, kinematic derivations, sensor specifications, and reactive behaviour rules, see [TECHNICAL_DETAILS.md](TECHNICAL_DETAILS.md).

To see what metrics are computed and how to log and analyze experiment outcomes, see [METRICS.md](METRICS.md).