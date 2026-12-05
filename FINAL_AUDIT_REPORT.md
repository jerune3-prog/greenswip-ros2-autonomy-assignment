# FINAL_AUDIT_REPORT.md — Greenswip Robotics ROS 2 Assignment Audit

**Audit Date:** 2026-12-05  
**Target Environment:** Ubuntu Linux + ROS 2 Jazzy (`Python 3.12.3`, `OpenCV 4.6.0`)  
**Project Folder:** `Greenswip_autonomy_sprint/`  
**Auditor Role:** Senior Robotics Software Engineer & Strict Internship Assignment Evaluator

---

## 1. Executive Summary

An end-to-end independent audit was performed against every requirement in `Greenswip_Robotics_ROS2_Assignment.pdf` and all project deliverables. All Python files, YAML configurations, launch files, RViz2 layouts, and `README.md` commands were inspected and executed directly on ROS 2 Jazzy, including real Nav2 C++ lifecycle configuration checks (`controller_server` and `planner_server`) and live GUI-display RViz2 config loading (`DISPLAY=:0`).

- **Codebase & Technical Pipeline:** All three modules pass functional, safety, kinematic, and runtime checks with zero terminal errors or warnings.
- **External Candidate Deliverables:** Public GitHub repository push, Google Form submission, and the unedited 2–3 minute voiceover screen recording must still be completed by the candidate prior to final form submission.

---

## 2. Requirement-by-Requirement Audit Checklist

### Module A — ROS 2 Localization, TF Tree & Sensor Fusion

| Requirement | Status | Evidence / Notes |
| :--- | :---: | :--- |
| Debug and correct `ekf_buggy.yaml` | **PASS** | Fixed `frequency` (`20.0`), `sensor_timeout` (`0.2`), `transform_timeout` (`0.1`), `odom0_config` (yaw=`false`, vy=`true`), `imu0_config` (ax=`false`, vyaw=`true`). Original preserved in `reference/ekf_buggy_original.yaml`. |
| Verify all sensor configurations (`odom0`, `imu0`) | **PASS** | `/wheel/odom` fuses `(x, y, vx, vy, vyaw)` avoiding the fixed identity orientation (`yaw=0.0`) in `mock_sensors.py`; `/imu/data` fuses `vyaw` (`cov=0.01`) avoiding constant `ax=0.02` bias. |
| Verify complete TF tree & check missing transforms | **PASS** | `mock_sensors.py` broadcasts `base_footprint -> base_link` (`z=0.15 m`); `launch/module_a_localization.launch.py` publishes `base_link -> imu_link` (`z=0.05 m`); `ekf_node` broadcasts `odom -> base_footprint`. `tf2_echo odom imu_link` resolved `[1.229, 0.416, 0.200]`, yaw `0.607 rad`. |
| Eliminate sensor timeout issues | **PASS** | Verified with `debug:=true`: `Timeout count: 0`, `TF error count: 0` (vs. continuous timeouts & ignored IMU measurements in baseline). |
| Verify `/odometry/filtered` publishing rate (before vs. after) | **PASS** | Baseline (`ekf_buggy_original.yaml`): `29.989–29.994 Hz` (driven by `0.01s` timeouts). Fixed: `19.993–20.005 Hz` (`min: 0.049s, max: 0.050–0.051s, std dev: 0.00019–0.00023s`). |
| Verify smooth position and yaw estimation | **PASS** | Filtered position tracks the `2.0 m` radius circle with `linear.x = 0.400 m/s`, `linear.y ~ 0.0`, `angular.z = 0.200 rad/s`, and yaw advancing at `0.200 rad/s`. |
| Check terminal warnings and errors | **PASS** | `ros2 launch launch/module_a_localization.launch.py` produced `ZERO_WARNINGS_OR_ERRORS` (new-style `--frame-id` flags used on `static_transform_publisher`). |

### Module B — Computer Vision & Robot Control

| Requirement | Status | Evidence / Notes |
| :--- | :---: | :--- |
| Detect green target using OpenCV (`sample_path.mp4`) | **PASS** | HSV mask (`[35, 60, 60]` to `[85, 255, 255]`) + morphological opening + moments (`m00 > 500`) detects target across all 450 frames (`640x480 @ 30 fps`). |
| Calculate target position and image centre | **PASS** | Computes `cx = m10 / m00`, `center_x = w / 2.0`, `error_px = cx - center_x` with correct REP-103 sign (`target right -> negative angular.z`). |
| Implement steering control with centre deadband | **PASS** | `deadband_px = 20.0` sets effective error to `0.0` near center; `42 of 173` messages in 7 s audit emitted `angular.z == 0.0` with forward speed. |
| Prevent steering oscillations & smooth angular velocity | **PASS** | PD control + EMA filter (`alpha = 0.35`) + slew limiter (`max_angular_step = 0.12 rad/s`); quantitative audit measured max step delta `0.12 rad/s` with smooth transitions. |
| Reduce forward speed during sharp turns | **PASS** | Straight/deadband `linear.x` avg/max: `0.500 / 0.500 m/s`; sharp turns (`\|angular.z\| > 0.5`): avg `0.159 m/s`, min `0.125 m/s`. |
| Enforce velocity limits (`0.5 m/s` linear, `0.8 rad/s` angular) | **PASS** | Observed across full 459–469 msg runs: `linear.x` in `[0.0, 0.5]`, `angular.z` in `[-0.8, 0.7177]`. |
| Subscribe to `/manual_override` (`std_msgs/Bool`) & immediate stop | **PASS** | Publishing `True` immediately logged `MANUAL OVERRIDE ACTIVE (True)` and emitted `(0.0, 0.0)` while ignoring frames; publishing `False` resumed tracking cleanly. |
| 0.5-second safety watchdog & automatic stop at video end | **PASS** | `0.05s` watchdog timer (`0.45s` threshold) halted robot `0.435 s` after `sample_path.mp4` ended (`Safety watchdog triggered (0.47s without frames) — robot stopped.`), holding `(0.0, 0.0)`. |
| Clean shutdown (`SIGINT`/`SIGTERM`) | **PASS** | Guarded `rclpy.ok()` and caught `ExternalShutdownException` / `RCLError`; exit return code `0` with zero tracebacks. |

### Module C — Nav2 Configuration & Simple Commander

| Requirement | Status | Evidence / Notes |
| :--- | :---: | :--- |
| Ackermann dimensions (`0.8m × 0.6m`) rectangular footprint | **PASS** | `footprint: "[[-0.4, -0.3], [-0.4, 0.3], [0.4, 0.3], [0.4, -0.3]]"` configured in `local_costmap` and `global_costmap`; `robot_radius` removed. `/local_costmap/published_footprint` verified at `0.80 m × 0.60 m`. |
| Minimum turning radius of `1.2 m` | **PASS** | `minimum_turning_radius: 1.2` in `SmacPlannerHybrid` and `regulated_linear_scaling_min_radius: 1.2` in RPP. |
| Regulated Pure Pursuit local controller | **PASS** | `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (`use_rotate_to_heading: false`, `allow_reversing: false`). Verified loading on real `nav2_controller` Jazzy lifecycle node (`Transitioning successful`). |
| Smac Hybrid-A* global planner + unknown-space restriction | **PASS** | `nav2_smac_planner::SmacPlannerHybrid` (`motion_model_for_search: "DUBIN"`, `allow_unknown: false`, `track_unknown_space: true`). Verified on real `nav2_planner` Jazzy lifecycle node: `Configured plugin GridBased of type SmacPlannerHybrid ... and not allowing unknown traversal. Tolerance 0.25.Using motion model: Dubin.` |
| Full closed-loop Nav2 path execution with `/map` + `/scan` | **NOT TESTED** | Out of scope for this assignment (PDF specifies lightweight `mock_nav2_server.py` without Gazebo/map server). Config syntax and plugin initialization verified on real Nav2 Jazzy nodes. |
| Execute 3 waypoints in `map` frame via `BasicNavigator` | **PASS** | Executed `[(2.0, 0.0), (4.0, 2.0), (2.0, 4.0)]` in `map` frame against `mock_nav2_server.py`; completed all 3 waypoints (`Waypoint mission succeeded!`). |
| Monitor `/pause_nav` & cancel immediately with logged warning | **PASS** | Publishing `std_msgs/Bool` `data: true` triggered logged warnings, `cancelTask()`, and `mock_nav2_server` `GOAL CANCELED — RECOVERY TRIGGERED!` within milliseconds (`TaskResult.CANCELED`). |
| RViz2 visualization configs (`module_a/b/c.rviz`) | **PASS** | All three `.rviz` configs loaded cleanly on `DISPLAY=:0` (`CLEAN_LOAD`, zero errors/warnings). |

### Project Structure, Documentation & Submission Deliverables

| Item | Status | Evidence / Notes |
| :--- | :---: | :--- |
| Python syntax & YAML validity | **PASS** | `py_compile` on all `.py` and `launch/*.py` + `yaml.safe_load` on all YAML and `.rviz` files passed (`FINAL_CHECK_OK`). |
| Dependencies & `requirements.txt` | **PASS** | `requirements.txt` covers `opencv-python`, `numpy`, `PyYAML`; ROS 2 Jazzy apt dependencies documented in `README.md` and verified installed. |
| Launch files & README commands | **PASS** | `module_a_localization.launch.py`, `module_b_vision.launch.py`, `module_c_nav2_mock.launch.py`, and `nav2_commander_task.py` all executed cleanly via exact `README.md` commands. |
| `DEBUG_LOG.md` completeness | **PASS** | Documents AI workflow, real bugs caught (`ekf_buggy` timeout/TF/yaw fight, `rclpy` shutdown `RCLError`, `waitUntilNav2Active()` deadlock, `mock_nav2_server` executor starvation), and truthful measurements. |
| Original files & backups | **PASS** | `mock_sensors.py` preserved untouched; original `ekf_buggy.yaml` backed up in `reference/ekf_buggy_original.yaml`. (`mock_nav2_server.py` minimally patched for `MultiThreadedExecutor` cancel responsiveness and documented.) |
| Public GitHub push & 2–3 min demo video | **NOT TESTED** | Candidate action required: initialize/push public GitHub repo, record 2–3 min unedited RViz2 + terminal video with mic active, and submit Google Form. |

---

## 3. Bugs Discovered & Fixes Applied During Engineering + Audit

1. **Module A — `ekf_buggy.yaml` Sensor Timeouts, Missing `imu_link` TF, Yaw Jump, & Accel Bias**:
   - Diagnosed `sensor_timeout: 0.01` vs. `20 Hz` sensors, missing `base_link -> imu_link` static TF, `odom0` fixed `yaw=0.0` fighting `vyaw=0.2`, and `imu0` constant `ax=0.02` with zero covariance. Fixed in `ekf_buggy.yaml` and `launch/module_a_localization.launch.py`.
2. **Module B — `rclpy` Shutdown `RCLError`**:
   - Fixed invalid-context publish race on `SIGINT`/`SIGTERM` in `Vision_control_starter.py` by checking `rclpy.ok()` and handling `ExternalShutdownException` / `RCLError`.
3. **Module C — `mock_nav2_server.py` Single-Threaded Cancel Starvation**:
   - Original `rclpy.spin(node)` blocked inside `time.sleep(0.1)` in `execute_callback`, preventing `cancel_callback` from running until all 3 waypoints finished. Fixed with `MultiThreadedExecutor(num_threads=4)` and `ReentrantCallbackGroup`, reducing cancel response time to `~7 ms`.
4. **Module C — Nav2 Jazzy Real-Node Audit**:
   - Verified `nav2_params_snippet.yaml` directly against real ROS 2 Jazzy `nav2_controller` and `nav2_planner` lifecycle nodes (`Transitioning successful`, zero parameter mismatches).

---

## 4. Remaining Issues & Known Limitations

1. **Zero Twist Covariance in `mock_sensors.py`**: `mock_sensors.py` leaves `odom.twist.covariance` all zeros. Because `mock_sensors.py` is preserved unmodified for compatibility, `robot_localization` logs `WARNING: measurement had very small error covariance` in its internal `debug:=true` log (no terminal warnings on normal runs, no estimation instability).
2. **First-Frame Derivative Step in `Vision_control_starter.py`**: On the first valid frame, `prev_norm_error` starts at `0.0`; slew-rate limiting (`max_angular_step = 0.12 rad/s`) prevents any `/cmd_vel` jump (`Max step delta angular.z: 0.12`).
3. **Debug Image Freeze During Manual Override**: While `/manual_override` is `True`, `process_frame()` returns early after publishing `(0.0, 0.0)` stop commands, so `/vision/debug_image` stops updating until override returns to `False` (safe for `/cmd_vel` control).
4. **Mocked Nav2 Execution**: Waypoint execution uses `mock_nav2_server.py` per the assignment brief; full closed-loop path planning/tracking with `/map` and `/scan` was not executed end-to-end (only Nav2 server configuration/plugin loading was executed on real Nav2 Jazzy nodes).

---

## 5. Final Verdict

**VERDICT: READY FOR SUBMISSION** *(codebase and ROS 2 technical implementation verified)*

All code, YAML configurations, launch files, RViz2 layouts, and documentation in `Greenswip_autonomy_sprint/` are complete, technically sound, and verified on ROS 2 Jazzy. Complete the remaining external submission steps (push to a public GitHub repository, record the 2–3 minute unedited voiceover demonstration video showing Modules A, B, and C, and submit the links via the assignment Google Form).
