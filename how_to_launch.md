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

## 6. How the Robot Sonar Logic Works (Purely Reactive)

- **No Cameras or Memory**: Camera device and simulation recognition ground-truth have been completely removed. Controllers are purely reactive: no inner state, no history buffers, no world model.
- **7-Sonar Array (110° FOV)**: Each robot is equipped with 7 ultrasonic sensors (`sonar_0` through `sonar_6`) spanning $-55^\circ$ to $+55^\circ$ (110° FOV, 25° aperture each, up to 4 m range) along the circular Roomba perimeter.
- **Circling by Default ($d \ge 4.0\text{ m}$)**: When no obstacles are detected in the 110° FOV, each robot circles according to its own individual linear speed ($0.40 - 0.55\text{ m/s}$) and curvature.
- **Detection & Following ($0.30\text{ m} \le d < 4.0\text{ m}$)**:
  - When an obstacle is detected in the 110° FOV, the robot computes the weighted centroid bearing of active sonar reflections and reactively turns towards it while keeping constant cruising speed.
  - When within $0.80\text{ m}$ (`slow_dist`), it smoothly decelerates towards $0.30\text{ m}$ (`min_dist`).
- **Escape / Turn Back ($d < 0.30\text{ m}$)**:
  - When an obstacle is closer than the safe threshold, the robot reactively reverses slightly ($v = -0.15\text{ m/s}$) while turning away at a sharp angle (opposite to the obstacle bearing).
  - This immediately breaks deadlocks and prevents robots from oscillating back and forth.
