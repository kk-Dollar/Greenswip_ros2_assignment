# GreenSwip — ROS 2 Localization, Perception-to-Control & Nav2 Pipeline

Robotics Software & AI Intern assignment. Three modules, all running on lightweight mock nodes
(no Gazebo/URDF), visualised in RViz2.

| Module | Topic | Status |
|---|---|---|
| A | robot_localization EKF + TF tree diagnosis | ✅ |
| B | Vision → `/cmd_vel` with deadband, turn slow-down, manual override, 0.5 s watchdog | ✅ |
| C | Nav2 (RPP + Smac Hybrid-A*) config for an Ackermann vehicle + Simple Commander with `/pause_nav` abort | ✅ |

AI-assisted workflow and every AI mistake found: [`DEBUG_LOG.md`](DEBUG_LOG.md).

## Environment
- Ubuntu 22.04, **ROS 2 Humble**, Python 3.10
- Packages: `robot_localization`, `tf2_ros`, `tf2_tools`, `rviz2`, `nav2_simple_commander`, `nav2_msgs`,
  `python3-opencv`

```bash
sudo apt install ros-humble-robot-localization ros-humble-tf2-tools ros-humble-rviz2 \
                 ros-humble-nav2-simple-commander ros-humble-nav2-msgs python3-opencv
```

No build step: launch files are run by path from the repository root.

```bash
git clone https://github.com/kk-Dollar/Greenswip_ros2_assignment.git
cd Greenswip_ros2_assignment
source /opt/ros/humble/setup.bash
```

## Repository layout
```
scripts/   mock_sensors.py (fixed), vision_control_starter.py (completed),
           nav2_commander_task.py (completed), mock_nav2_server.py (concurrency fix)
config/    ekf.yaml (fixed), ekf_buggy.yaml (original), nav2_params_snippet.yaml
launch/    module_a.launch.py, module_b.launch.py, module_c.launch.py
rviz/      RViz2 configs per module
media/     sample_path.mp4
docs/      module_a_measurements.md (before/after evidence)
```

---

## Module A — Localization, TF tree & sensor fusion

### Run
```bash
ros2 launch launch/module_a.launch.py                 # fixed pipeline + RViz2
# terminal 2
ros2 topic hz /odometry/filtered
ros2 run tf2_tools view_frames                        # writes frames_*.pdf
```
Reproduce the original buggy behaviour:
```bash
ros2 launch launch/module_a.launch.py ekf_config:=config/ekf_buggy.yaml publish_imu_tf:=false
```
Show robot_localization's internal warnings (they are not printed to the console in Humble):
```bash
ros2 run robot_localization ekf_node --ros-args --params-file config/ekf_buggy.yaml \
     -p debug:=true -p debug_out_file:=/tmp/rl_debug.txt
```

### Root causes and fixes
| # | Evidence | Root cause | Fix |
|---|---|---|---|
| 1 | `Could not transform measurement into base_footprint. Ignoring...` ×232 in 5 s (debug output) | IMU is stamped `imu_link`, but no `base_link → imu_link` transform existed → **every IMU message discarded** | Static TF in `launch/module_a.launch.py` (assumed mount: x = 0.10 m, z = 0.05 m, axes aligned) |
| 2 | EKF yaw stuck ≈ 0.02 rad while robot drives a circle | `mock_sensors.py` never set odom orientation → quaternion (0,0,0,0); config fused that "yaw" with variance 0.02 | Publish valid yaw (0.2·t) in the mock; fuse only odom **velocities** (vx, vy, vyaw) |
| 3 | `measurement had very small error covariance for index 6/7/11` | Odom twist covariance all zeros ("perfectly certain") | Realistic twist covariances in the mock |
| 4 | `Sensor timeout!` ×64 in 5 s | `sensor_timeout: 0.01` s < 0.05 s sensor period | `sensor_timeout: 0.1` |
| 5 | Rate 19.96 Hz, uneven 33/67 ms gaps after fix 4 | 30 Hz filter loop, 20 Hz sensors: only published on cycles with new data | `predict_to_current_time: true` |
| 6 | Design | IMU constant `ax = 0.02` contradicts constant 0.4 m/s; pose + velocity from one source double-counts | Fuse IMU yaw rate only |

### Before vs after
| | Before (`ekf_buggy.yaml`) | After (`ekf.yaml`) |
|---|---|---|
| Console warnings | none printed (failures silent) | none |
| Debug-stream warnings (5 s) | 232 TF failures, 348 covariance, 64 timeouts | 2 TF (startup race only), 0, 0 |
| `ros2 topic hz /odometry/filtered` | 30.000 Hz (inflated by timeout cycles) | 30.000 Hz, std dev 0.00018 s |
| IMU data used | 0 % | 100 % after first 2 msgs |
| Yaw correctness | 0.021 rad at top of circle (true ≈ π) | matches geometry (−1.743 vs −1.75 rad) |

Full logs: [`docs/module_a_measurements.md`](docs/module_a_measurements.md).

---

## Module B — Perception-to-control with damping & hardware safety

### Run
```bash
ros2 launch launch/module_b.launch.py            # node + rqt_image_view on /vision/debug_image
# terminal 2
ros2 topic echo /cmd_vel
# terminal 3 — manual override
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: true}"    # immediate zero Twist
ros2 topic pub --once /manual_override std_msgs/msg/Bool "{data: false}"   # resume autonomy
```
Let the 15 s video finish to see the watchdog: `WATCHDOG: no camera frame for 0.35 s -> zero velocity`.

### Control pipeline (`scripts/vision_control_starter.py`)
```
frame → HSV mask (green) → centroid cx → error e = (cx − W/2)/(W/2) ∈ [−1, 1]
      → deadband (|e| < 0.08 → 0, continuous rescale outside) → ω_raw = −Kp·e  (Kp = 1.2)
      → EMA low-pass ω = 0.3·ω_raw + 0.7·ω_prev → clamp ±0.8 rad/s
      → v = v_max · max(0.2, 1 − |ω|/ω_max) → clamp [0, 0.5] m/s → /cmd_vel
```
| Requirement | Implementation |
|---|---|
| Velocity limits | `max_linear_vel` 0.5 / `max_angular_vel` 0.8 (starter values), hard clamps on output |
| No jitter near centre | Deadband ±8 % of half-width (≈ 26 px) + EMA smoothing. Deadband is *continuous* (rescaled) so there is no step when the target crosses its edge |
| Slow down in sharp turns | Linear speed scales with `1 − |ω|/ω_max`, floor 20 % (0.1 m/s) so the vehicle keeps steering authority (Ackermann cannot turn while stationary) |
| Manual override | `/manual_override` callback publishes an explicit zero `Twist` **immediately** and latches; every frame publishes zero while latched; `False` releases |
| 0.5 s watchdog | Independent 20 Hz timer; no frame for 0.30 s → zero `Twist`, re-asserted every 50 ms. Worst case 0.30 + 0.05 = 0.35 s |
| Watchdog independence | Vision and safety callbacks are in separate callback groups on a `MultiThreadedExecutor`, so a blocked frame read can never delay a stop; shared state guarded by a lock |
| Original bug | `if not ret: return` silently stopped publishing — a motor driver keeps the *last* command, so the robot would drive on. Now the watchdog actively commands zero |

### Measured (recorded every `/cmd_vel` msg with arrival time; override at t = 5 s, release at 7 s)
| Check | Result |
|---|---|
| max \|v\|, max \|ω\| | 0.500 m/s, 0.800 rad/s |
| ω while target centred (t ≈ 4–5 s) | exactly 0.000 |
| v at ω = −0.8 rad/s (hard right turn) | 0.100 m/s (vs 0.500 straight) |
| Override → first zero Twist | 1.8 ms; 59/59 messages zero during override |
| Last frame → first zero Twist (video end) | 350 ms (< 500 ms) |

---

## Module C — Nav2 configuration & Simple Commander interrupt

### Run
```bash
ros2 launch launch/module_c.launch.py          # mock Nav2 server + map->odom static TF + RViz2
# terminal 2 — start the 3-waypoint mission (~7.5 s, 2.5 s per waypoint in the mock)
python3 scripts/nav2_commander_task.py
# terminal 3 — abort mid-run
ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```
On startup the mock server logs the configuration it parsed:
```
Active Planner: nav2_smac_planner/SmacPlannerHybrid
Active Controller: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
Active Footprint: [[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]
```
RViz2 (fixed frame `map`): orange rectangle = `/local_costmap/published_footprint`, green spheres =
`/nav2_visual_markers` (waypoints), blue arrow = `/simulated_nav_pose`.

### `config/nav2_params_snippet.yaml` — tuning logic
Plugin and parameter names were checked against the installed Humble plugin XML/libraries.

| Constraint | Setting | Why |
|---|---|---|
| Ackermann, 1.2 m min turning radius | `SmacPlannerHybrid`, `motion_model_for_search: DUBIN`, `minimum_turning_radius: 1.2` | Hybrid-A* searches (x, y, θ) with car-like motion primitives, so every path is drivable. (Stock Humble NavFn plans grid paths assuming in-place rotation) |
| Don't traverse unknown space | `allow_unknown: false` | |
| Cannot rotate in place | RPP `use_rotate_to_heading: false` | Rotate-to-heading commands v = 0, ω ≠ 0 — physically impossible for a car |
| Forward-only, consistent with planner | `allow_reversing: false` | DUBIN plans never contain reverse segments |
| Smooth tracking | velocity-scaled lookahead (1.5 s, clamped 0.6–1.5 m), `use_interpolation: true` | Longer lookahead = smoother steering; min 0.6 m avoids demanding curvature tighter than the vehicle can achieve |
| Slow in curves / near obstacles | `use_regulated_linear_velocity_scaling` (min radius 2.0 m), cost-regulated scaling, approach scaling | Speed is reduced before the 1.2 m physical limit is reached |
| Rectangular footprint | `footprint: "[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]"` (string, as Nav2 expects); `robot_radius: 0.22` removed | The old circle was the wrong shape and too small (true half-diagonal = 0.5 m). Also set on the **global** costmap, because Smac Hybrid collision-checks the oriented footprint there |
| Speed limit | `desired_linear_vel: 0.5` | Same limit as Module B |

### `scripts/nav2_commander_task.py`
- Builds 3 `PoseStamped` goals in `map`: (2, 0, 0°) → (4, 2, 90°) → (2, 4, 180°), spaced so consecutive headings
  are reachable with a 1.2 m turning radius; sends them with `BasicNavigator.followWaypoints()`.
- Subscribes to `/pause_nav` **on the BasicNavigator node**, so the callback runs every time `isTaskComplete()` spins it.
  The callback logs a warning and sets a flag; the main loop calls `cancelTask()` (which spins the node itself — calling
  it from inside a callback would be a nested spin). Final `TaskResult` is reported.
- Does **not** call `waitUntilNav2Active()`: in the installed source it loops forever until `amcl/get_state` and
  `bt_navigator/get_state` report `active` — the mock has neither, so it would hang.

### Bug found in the provided `mock_nav2_server.py`
| | |
|---|---|
| Symptom | `/pause_nav` received and `cancelTask()` called, but the robot continued to waypoints 2 and 3, mission reported **SUCCEEDED**, no `GOAL CANCELED` log; `cancelTask()` blocked 3.9 s |
| Root cause | `execute_callback` runs a blocking `time.sleep()` loop on the single-threaded `rclpy.spin()` executor → the cancel-request service is never serviced while the goal executes, so `is_cancel_requested` can never become `True`. Same starvation froze the 0.2 s footprint timer during motion |
| Fix | `ReentrantCallbackGroup` for the action server + footprint timer, `MultiThreadedExecutor(num_threads=4)` |
| Result | pause received → server `GOAL CANCELED` in **72 ms**, commander result `CANCELED` after **174 ms**; footprint publishes 22 distinct positions during motion (was frozen) |

---

## Assumptions
- IMU mounting offset (0.10, 0, 0.05) m relative to `base_link`, identity rotation — not given in the brief.
- Module B: target lost (no green blob ≥ 300 px) → stop. Safest default; the brief does not specify search behaviour.
- Module B: video frames are read at 30 Hz by a timer (stand-in for a camera topic subscription).
- Module C: `base_link` at the geometric centre of the 0.8 × 0.6 m body; forward-only driving (DUBIN). The mock
  translates the footprint but does not rotate it with heading (mock limitation, not changed).
- Module C: `map → odom` identity static TF is published only so RViz2 knows the `map` frame (no localization in the mock).
- `vision_control_starter.py` renamed from `Vision_control_starter.py` (zip) to match the brief.
