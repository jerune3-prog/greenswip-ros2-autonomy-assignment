# DEBUG_LOG.md — AI-Assisted Engineering & Debugging Log

This document records the debugging workflow, actual ROS 2 runtime observations, AI pitfalls caught, and verification measurements across Modules A, B, and C on **ROS 2 Jazzy (Ubuntu Linux)**.

---

## 1. AI Tooling & Initial Prompts Used

- **AI Assistant**: Gemini (coding & robotics engineering assistant inside IDE workspace).
- **Initial Workflow**:
  1. Inspected `Greenswip_Robotics_ROS2_Assignment.pdf` and all 7 provided files (`mock_sensors.py`, `ekf_buggy.yaml`, `Vision_control_starter.py`, `sample_path.mp4`, `nav2_params_snippet.yaml`, `nav2_commander_task.py`, `mock_nav2_server.py`).
  2. Verified installed ROS 2 Jazzy packages (`robot_localization`, `nav2_regulated_pure_pursuit_controller`, `nav2_smac_planner`, `nav2_simple_commander`) and inspected Jazzy source/XML plugin definitions before writing YAML or Python code.
  3. Measured baseline failure behavior live before applying fixes.

---

## 2. Technical Pitfalls & Mistakes Caught During Verification

### Pitfall 1 (Module A): `ekf_node` Silent Drops & Misleading Baseline Publish Rate
- **What happened**: Running `mock_sensors.py` with the unmodified `ekf_buggy.yaml` showed `/odometry/filtered` publishing at `29.99 Hz` (`ros2 topic hz`), which superficially looked healthy—and no TF error appeared on default `INFO` stdout.
- **Systematic Isolation**: Enabled `robot_localization` diagnostics and `debug:=true` (`debug_out_file`) to inspect the internal EKF loop. Found three hidden runtime failures:
  1. `Could not transform measurement into base_footprint. Ignoring...` — `imu0` (`/imu/data` in `imu_link`) was being silently discarded on every message because `mock_sensors.py` only broadcasts `base_footprint -> base_link` and omits `imu_link`.
  2. `Sensor timeout! ... delta is 0.04066s` — `sensor_timeout: 0.01` was smaller than the `20 Hz` (`0.05s`) sensor interval, causing the filter to time out on almost every 30 Hz cycle and publish blind prediction steps (creating the misleading `29.99 Hz` rate).
  3. Yaw stuck near `0.022 rad` (`orientation.z = 0.0111`) across 3+ seconds of circular motion — `mock_sensors.py` leaves `odom.pose.pose.orientation` fixed at `(0, 0, 0, 1)` (`yaw = 0.0`), while `odom0_config` fused absolute `yaw = true` alongside `vyaw = 0.2 rad/s`.
- **Fix Applied & Verified**:
  - Added static TF `base_link -> imu_link` (`z = 0.05 m`) with Jazzy new-style CLI flags (`--x ... --frame-id ... --child-frame-id ...`, eliminating the deprecated positional-argument warning).
  - Set `frequency: 20.0`, `sensor_timeout: 0.2`, `transform_timeout: 0.1`.
  - Set `odom0_config` yaw to `false` (and `vy: true` for the `0.0` Ackermann lateral constraint); disabled `imu0` `linear_acceleration.x` (`0.02` constant bias with zero covariance) while keeping `imu0` `vyaw: true`.
  - Re-ran with `debug:=true`: confirmed **`Timeout count: 0`** and **`TF error count: 0`**, and observed yaw advancing smoothly at `0.200 rad/s` around the 2.0 m radius circle. *(Note: `WARNING: measurement had very small error covariance` still appears internally for `odom.twist` because `mock_sensors.py` leaves `twist.covariance` zeroed and was kept unmodified for compatibility.)*

### Pitfall 2 (Module B): `rclpy` Shutdown Race Condition (`RCLError`)
- **What happened**: After completing `Vision_control_starter.py`, manual override and the 0.5s watchdog worked functionally, but terminating the node with `SIGINT`/`SIGTERM` raised `rclpy._rclpy_pybind11.RCLError: Failed to publish: publisher's context is invalid` when `destroy_node()` or an active timer callback ran right as `rclpy` invalidated the context.
- **Fix Applied & Verified**: Guarded publishers with `if not rclpy.ok(): return`, caught `ExternalShutdownException` and `RCLError` during shutdown in `main()` and `destroy_node()`, and re-tested to confirm clean exit (`Return code: 0`, zero tracebacks).

### Pitfall 3 (Module C): `waitUntilNav2Active()` Deadlock & `mock_nav2_server.py` Executor Starvation
- **Pitfall 3a — `BasicNavigator.waitUntilNav2Active()`**: Inspecting `/opt/ros/jazzy/lib/python3.12/site-packages/nav2_simple_commander/robot_navigator.py` showed `waitUntilNav2Active()` blocks indefinitely on `amcl` and `bt_navigator` lifecycle `GetState` services, which do not exist in `mock_nav2_server.py`. Omitted `waitUntilNav2Active()` and called `navigator.followWaypoints(waypoints)` directly.
- **Pitfall 3b — `mock_nav2_server.py` Single-Threaded Cancel Starvation**: During live runtime testing of `/pause_nav True`, `nav2_commander_task.py` logged `Canceling current task.` at `t=1.2s`, **yet `mock_nav2_server.py` continued through all 3 waypoints and succeeded 6.2s later without ever invoking `cancel_callback`!**
  - **Root Cause**: `mock_nav2_server.py` used single-threaded `rclpy.spin(node)` while `execute_callback` blocked the sole executor thread inside `time.sleep(0.1)` for 7.5 seconds, starving incoming cancel service requests.
  - **Fix Applied & Verified**: Added `MultiThreadedExecutor(num_threads=4)` and `ReentrantCallbackGroup` to `mock_nav2_server.py` (preserving all topics, action names, parameters, and log strings). Re-testing confirmed `mock_nav2_server` received cancellation **7 ms** after `cancelTask()` (`GOAL CANCELED — RECOVERY TRIGGERED!`) and `nav2_commander_task.py` exited cleanly with `TaskResult.CANCELED` in `0.17s`.

### Pitfall 4 (Module C): Nav2 Jazzy Plugin & Ackermann Parameter Checks
- Verified exact Jazzy plugin class names directly from `/opt/ros/jazzy/share/nav2_regulated_pure_pursuit_controller/nav2_regulated_pure_pursuit_controller.xml` and `/opt/ros/jazzy/share/nav2_smac_planner/smac_plugin_hybrid.xml`:
  - `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
  - `nav2_smac_planner::SmacPlannerHybrid`
- Avoided differential-drive assumptions in RPP by explicitly setting `use_rotate_to_heading: false` and `allow_reversing: false` alongside `regulated_linear_scaling_min_radius: 1.2`.

---

## 3. Observed Before vs. After Runtime Measurements

### Module A (`ekf_node` + `mock_sensors.py`)
| Metric | Before Fix (`ekf_buggy_original.yaml`) | After Fix (`ekf_buggy.yaml` + static TF) |
| :--- | :--- | :--- |
| `/odometry/filtered` rate (`ros2 topic hz`) | `29.989 – 29.994 Hz` (driven by `0.01s` timeouts) | `20.000 – 20.005 Hz` (`min: 0.049s, max: 0.051s, std dev: 0.00023s`) |
| `Sensor timeout!` count (4 s `debug:=true`) | Continuous (every cycle between 20 Hz msgs) | `0` |
| TF transform errors (`imu_link -> base_footprint`) | Continuous (`Could not transform measurement into base_footprint. Ignoring...`) | `0` |
| Filtered Yaw behavior | Stuck near `0.022 rad` (`z=0.0111`) | Smooth rotation at `0.200 rad/s` matching `vyaw` |

### Module B (`Vision_control_starter.py` + `sample_path.mp4`)
- Total `/cmd_vel` messages in 17 s run: `469`
- Speed bounds observed: `linear.x` in `[0.0, 0.5] m/s`, `angular.z` in `[-0.8, 0.7177] rad/s`
- Center deadband (`|error| <= 20 px`): `42 of 173` messages in 7 s tracking test emitted `angular.z == 0.0` with positive forward velocity (zero center jitter)
- `/manual_override True`: immediate `(0.0, 0.0)` output while active; resumed cleanly on `False`
- Video end watchdog: video ended at `t = 1796450621.1145s`; watchdog triggered at `t = 1796450621.5494s` (**0.435 s** elapsed, logged `0.47s without frames`, strictly within `0.5 s`) with final `/cmd_vel = (0.0, 0.0)`

### Module C (`mock_nav2_server.py` + `nav2_commander_task.py`)
- Server loaded plugins: `nav2_smac_planner::SmacPlannerHybrid` and `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
- Published footprint (`/local_costmap/published_footprint`): `[(1.99, 3.3), (1.99, 3.9), (2.79, 3.9), (2.79, 3.3)]` (`0.80 m × 0.60 m` rectangle)
- Run 1 (no pause): Completed all 3 waypoints in `map` frame (`Waypoint mission succeeded!`)
- Run 2 (`/pause_nav True` mid-run): `nav2_commander_task.py` logged warning & canceled goal -> `mock_nav2_server` logged `GOAL CANCELED — RECOVERY TRIGGERED!` in `~7 ms` -> clean exit with `TaskResult.CANCELED`.
