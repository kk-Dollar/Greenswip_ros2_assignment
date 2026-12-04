# GreenSwip — ROS 2 Localization, Perception-to-Control & Nav2 Pipeline

Robotics Software & AI Intern assignment. Three modules, all running on lightweight mock nodes
(no Gazebo/URDF), visualised in RViz2.

| Module | Topic | Status |
|---|---|---|
| A | robot_localization EKF + TF tree diagnosis | ✅ |
| B | Vision → `/cmd_vel` with deadband, turn slow-down, manual override, 0.5 s watchdog | in progress |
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

## Assumptions
- IMU mounting offset (0.10, 0, 0.05) m relative to `base_link`, identity rotation — not given in the brief.
- `vision_control_starter.py` renamed from `Vision_control_starter.py` (zip) to match the brief.
