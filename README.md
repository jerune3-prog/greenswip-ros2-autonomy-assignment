# GreenSwip Robotics — ROS 2 Software & AI Internship Assignment

Complete, tested ROS 2 autonomy pipeline covering **EKF Sensor Fusion & TF Localization (Module A)**, **OpenCV Vision-to-Control with Hardware Safety (Module B)**, and **Ackermann Nav2 Configuration & Simple Commander Interrupts (Module C)**.

Verified on **Ubuntu Linux + ROS 2 Jazzy** (`Python 3.12.3`, `OpenCV 4.6.0`).

---

## Project Structure

```text
Greenswip_autonomy_sprint/
├── ekf_buggy.yaml                      # Corrected robot_localization EKF configuration (Module A)
├── mock_sensors.py                     # Provided mock /wheel/odom & /imu/data publisher (Module A)
├── Vision_control_starter.py           # Completed OpenCV tracking + safety controller (Module B)
├── sample_path.mp4                     # Provided 640x480 @ 30fps test video (Module B)
├── nav2_params_snippet.yaml            # Completed Ackermann Nav2 RPP + Smac Hybrid-A* + footprint (Module C)
├── nav2_commander_task.py              # Completed BasicNavigator 3-waypoint & /pause_nav client (Module C)
├── mock_nav2_server.py                 # Mock FollowWaypoints server (updated with MultiThreadedExecutor for live cancel)
├── launch/
│   ├── module_a_localization.launch.py # Launches mock_sensors, base_link->imu_link TF, and ekf_node
│   ├── module_b_vision.launch.py       # Launches Vision_control_starter.py with sample_path.mp4
│   └── module_c_nav2_mock.launch.py    # Launches mock_nav2_server.py with nav2_params_snippet.yaml
├── rviz/
│   ├── module_a.rviz                   # Pre-configured RViz2 layout for TF + /odometry/filtered
│   ├── module_b.rviz                   # Pre-configured RViz2 layout for /vision/debug_image
│   └── module_c.rviz                   # Pre-configured RViz2 layout for footprint + waypoints + nav pose
├── reference/
│   └── ekf_buggy_original.yaml         # Original unmodified ekf_buggy.yaml for before/after comparison
├── README.md
├── DEBUG_LOG.md
├── requirements.txt
└── .gitignore
```

---

## Prerequisites & Environment Setup

### 1. ROS 2 System Packages (Ubuntu / ROS 2 Jazzy)
```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-robot-localization \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-simple-commander \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-tools \
  ros-jazzy-rviz2
```

### 2. Python Packages
```bash
pip install -r requirements.txt
```

### 3. Source ROS 2 in Every Terminal
```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/Greenswip_autonomy_sprint
```

---

## Module A: Localization, TF Tree & Sensor Fusion (`ekf_buggy.yaml`)

### Root Causes Diagnosed
1. **Sensor Timeout Misconfiguration (`sensor_timeout: 0.01`)**: `mock_sensors.py` publishes at `20 Hz` (`0.05s` period), so `0.01s` caused constant sensor-timeout prediction fallbacks between normal messages. Fixed to `0.2s` and matched `frequency: 20.0`.
2. **Missing TF Frame (`base_link -> imu_link`)**: `mock_sensors.py` broadcasts `base_footprint -> base_link` (`z = 0.15m`) but omits `imu_link`, causing `robot_localization` to drop `/imu/data` (`Could not transform measurement into base_footprint. Ignoring...`). Fixed by publishing a static transform `base_link -> imu_link` (`z = 0.05m`) in `launch/module_a_localization.launch.py`.
3. **Conflicting Yaw in `odom0_config`**: `mock_sensors.py` leaves `odom.pose.pose.orientation` at identity (`yaw = 0.0`) while moving along a 2.0 m circle with `vyaw = 0.2 rad/s`. Fusing absolute `yaw` (`true`) fought `vyaw` (`0.2`), pinning filtered yaw near `0.02 rad`. Fixed by setting `odom0_config` yaw to `false` and fusing `vx`, `vy` (`0.0` Ackermann constraint), and `vyaw`.
4. **Unreliable IMU Linear Acceleration (`imu0_config`)**: `mock_sensors.py` outputs a constant `linear_acceleration.x = 0.02` with zero covariance while `vx = 0.4 m/s` is constant. Disabled `ax` (`false`) and fused `vyaw` (`true`) from `/imu/data` (which has valid covariance `0.01`).

### Commands to Run & Measure

**Launch Module A (sensors + static TF + EKF):**
```bash
ros2 launch launch/module_a_localization.launch.py
```

**Verify complete TF chain (`odom -> base_footprint -> base_link -> imu_link`):**
```bash
ros2 run tf2_ros tf2_echo odom imu_link
```

**Measure `/odometry/filtered` publishing rate (before vs. after):**
```bash
# Baseline (before fix, using reference/ekf_buggy_original.yaml):
# ~29.99 Hz driven by 0.01s sensor timeouts with yaw pinned near 0.02 rad and IMU ignored.

# After fix:
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered
```
Expected after fix: steady `20.00 Hz` (`min: 0.049s, max: 0.051s, std dev: ~0.0002s`), smooth circular trajectory with `linear.x = 0.4 m/s`, `angular.z = 0.2 rad/s`, and monotonically advancing yaw.

**Visualize in RViz2:**
```bash
rviz2 -d rviz/module_a.rviz
```

---

## Module B: Computer Vision & Safe Velocity Control (`Vision_control_starter.py`)

### Key Features Implemented
- **Green Target Detection**: HSV mask (`[35, 60, 60]` to `[85, 255, 255]`) + morphological opening + image moments centroid (`cx`, `cy`) when `m00 > 500`.
- **Center Deadband & Oscillation Damping**: `±20 px` center deadband (`angular.z = 0.0` inside deadband) with continuous boundary transition, PD steering (`kp = 1.2`, `kd = 0.12`), EMA low-pass filtering (`alpha = 0.35`), and angular slew-rate limiting (`0.12 rad/s` per 30 Hz step).
- **Turn Speed Modulation & Limits**: Forward speed smoothly scales down by up to 75% during sharp turns; hard-clamped to `linear.x <= 0.5 m/s` and `|angular.z| <= 0.8 rad/s`.
- **Manual Override (`/manual_override`, `std_msgs/Bool`)**: Publishes explicit `(0.0, 0.0)` immediately when `True` is received and ignores autonomous commands until `False`.
- **0.5-Second Safety Watchdog**: Dedicated 20 Hz watchdog timer stops the robot (`0.0, 0.0`) within `0.45s` (`< 0.50s`) if frames stop arriving or `sample_path.mp4` ends.
- **RViz2 Debug Stream**: Publishes annotated frames (centerline, deadband bounds, target centroid, velocity telemetry) on `/vision/debug_image`.

### Commands to Run & Verify

**Terminal 1 — Start Vision Control Node:**
```bash
ros2 launch launch/module_b_vision.launch.py
```
*(Or directly: `python3 Vision_control_starter.py --ros-args -p video_path:=sample_path.mp4`)*

**Terminal 2 — Monitor `/cmd_vel`:**
```bash
ros2 topic echo /cmd_vel
```

**Terminal 3 — Trigger & Release `/manual_override`:**
```bash
# Immediate stop (0.0 linear and angular velocity)
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"

# Resume autonomous tracking
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"
```

**Optional — View Debug Image in RViz2:**
```bash
rviz2 -d rviz/module_b.rviz
```

Let the 15-second `sample_path.mp4` finish naturally to observe the 0.5s watchdog trigger (`Safety watchdog triggered (0.47s without frames) — robot stopped.`) and final `(0.0, 0.0)` stop command on `/cmd_vel`.

---

## Module C: Ackermann Nav2 Configuration & Commander Interrupt

### Ackermann Vehicle Specifications Applied (`nav2_params_snippet.yaml`)
- **Controller (`controller_server`)**: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` with `use_rotate_to_heading: false`, `allow_reversing: false`, `regulated_linear_scaling_min_radius: 1.2`, and `desired_linear_vel: 0.5`.
- **Global Planner (`planner_server`)**: `nav2_smac_planner::SmacPlannerHybrid` with `motion_model_for_search: "DUBIN"`, `minimum_turning_radius: 1.2`, `allow_unknown: false`, and `smooth_path: true`.
- **Costmap Geometry (`local_costmap` & `global_costmap`)**: Replaced `robot_radius: 0.22` with exact 0.8 m × 0.6 m rectangular footprint `"[[-0.4, -0.3], [-0.4, 0.3], [0.4, 0.3], [0.4, -0.3]]"` and `track_unknown_space: true`.

### Engineering Note on `mock_nav2_server.py` & `BasicNavigator`
1. `mock_nav2_server.py` exposes only the `follow_waypoints` action server (no `amcl` or `bt_navigator` lifecycle services), so `nav2_commander_task.py` intentionally omits `waitUntilNav2Active()` and invokes `navigator.followWaypoints(...)` directly.
2. The original `mock_nav2_server.py` used single-threaded `rclpy.spin(node)` with blocking `time.sleep(0.1)` inside `execute_callback`, which prevented `cancel_callback` from running until all waypoints finished. Updated `mock_nav2_server.py` to use `MultiThreadedExecutor` + `ReentrantCallbackGroup` while preserving all topic names, parameters, and log formats.

### Commands to Run & Verify

**Terminal 1 — Start Mock Nav2 Server:**
```bash
ros2 launch launch/module_c_nav2_mock.launch.py
```

**Terminal 2 — Open RViz2 (Fixed Frame `map`):**
```bash
rviz2 -d rviz/module_c.rviz
```

**Terminal 3 — Run 3-Waypoint Mission (`map` frame):**
```bash
python3 nav2_commander_task.py
```
Waypoints executed: `(2.0, 0.0)`, `(4.0, 2.0)`, `(2.0, 4.0)`.

**Terminal 4 — Trigger Mid-Run Interrupt (`/pause_nav`):**
```bash
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```
Expected output:
- `nav2_commander_task.py` logs `PAUSE_NAV RECEIVED (True) — Interrupting and canceling active navigation task!` and calls `navigator.cancelTask()`.
- `mock_nav2_server.py` logs `GOAL CANCELED — RECOVERY TRIGGERED!` within milliseconds and halts motion.

---

## Engineering Assumptions Documented
- **IMU Mounting Offset**: Static transform `base_link -> imu_link` placed at `(0.0, 0.0, 0.05)` m with zero rotation, since `mock_sensors.py` does not specify an offset.
- **Ackermann Motion Direction**: Forward-only (`allow_reversing: false` in RPP, `"DUBIN"` in Smac Hybrid-A*) aligned with `use_rotate_to_heading: false`.
- **Watchdog Threshold**: Set to `0.45s` with a `0.05s` timer so frame loss or video end always triggers a stop strictly within the `0.50s` requirement.
