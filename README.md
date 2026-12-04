# GreenSwip — ROS 2 Localization, Perception-to-Control & Nav2 Pipeline

Robotics Software & AI Intern assignment. Three modules, all running on lightweight mock nodes
(no Gazebo/URDF), visualised in RViz2.

| Module | Topic | Status |
|---|---|---|
| A | robot_localization EKF + TF tree diagnosis | ✅ |
| B | Vision → `/cmd_vel` with deadband, turn slow-down, manual override, 0.5 s watchdog | ✅ |
| C | Nav2 (RPP + Smac Hybrid-A*) config for an Ackermann vehicle + Simple Commander with `/pause_nav` abort | in progress |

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
scripts/   mock_sensors.py, vision_control_starter.py, nav2_commander_task.py, mock_nav2_server.py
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

## Assumptions
- IMU mounting offset (0.10, 0, 0.05) m relative to `base_link`, identity rotation — not given in the brief.
- Module B: target lost (no green blob ≥ 300 px) → stop. Safest default; the brief does not specify search behaviour.
- Module B: video frames are read at 30 Hz by a timer (stand-in for a camera topic subscription).
- `vision_control_starter.py` renamed from `Vision_control_starter.py` (zip) to match the brief.
