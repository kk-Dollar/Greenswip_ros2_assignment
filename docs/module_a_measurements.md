# Module A measurements (BEFORE fix — ekf_buggy.yaml, unmodified mock_sensors.py)

Captured 2026-12-04 22:57 IST, ROS 2 Humble, robot_localization 3.5.5

## Console output of ekf_node
```
(no warnings printed — only the SIGINT line on shutdown)
```

## ros2 topic hz /odometry/filtered
```
average rate: 30.000
	min: 0.033s max: 0.034s std dev: 0.00020s window: 214
average rate: 30.000
	min: 0.033s max: 0.034s std dev: 0.00020s window: 244
```

## robot_localization debug output (debug:=true) — counts over ~5 s
```
    232 Could not transform measurement into base_footprint. Ignoring...
    116 WARNING: measurement had very small error covariance for index 7. Adding some noise to maintain filter stability.
    116 WARNING: measurement had very small error covariance for index 6. Adding some noise to maintain filter stability.
    116 WARNING: measurement had very small error covariance for index 11. Adding some noise to maintain filter stability.
     64 Sensor timeout! ...
```

## Sample state: tf2_echo odom base_link
```
At time 1796405138.177223595
- Translation: [-0.469, 3.922, 0.150]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.011, 1.000]
- Rotation: in RPY (radian) [0.000, -0.000, 0.021]
- Rotation: in RPY (degree) [0.000, -0.000, 1.208]
```
Robot is at the top of its 2 m-radius circle (y≈3.8) so true heading ≈ π rad, but EKF yaw = 0.021 rad.

---

# Module A measurements (AFTER fix — config/ekf.yaml, launch/module_a.launch.py)

Captured 2026-12-04 ~23:20 IST, same machine.

## Console output of ekf_node
```
(no warnings)
```

## ros2 topic hz /odometry/filtered
```
average rate: 30.000
	min: 0.033s max: 0.034s std dev: 0.00018s window: 246
```

## robot_localization debug output (debug:=true) — counts over ~5 s
```
      2 Could not transform measurement into base_footprint. Ignoring...   <- first 2 IMU msgs only (startup race, before static TF is received)
      0 WARNING: measurement had very small error covariance ...
      0 Sensor timeout! ...
    124 IMU twist measurements processed (previously all discarded)
```

## TF tree (ros2 run tf2_tools view_frames)
```
odom -> base_footprint   (EKF, ~30 Hz)
base_footprint -> base_link   (static, mock_sensors.py)
base_link -> imu_link   (static, launch/module_a.launch.py)  <- was missing
```

## Smoothness / correctness
- Over 4 s (121 msgs): max yaw step between messages 0.0067 rad, max position step 0.0134 m
  (= 0.2 rad/s x 33 ms and 0.4 m/s x 33 ms -> no jumps).
- Sample: position (-1.964, 2.347) on the 2 m circle -> geometric heading ≈ -1.75 rad; EKF yaw = -1.743 rad.

## Intermediate step worth noting
With only sensor_timeout fixed (0.01 -> 0.1), the rate dropped to 19.96 Hz (min 0.033 s, max 0.067 s,
std dev 0.0167 s): the filter only published on cycles with new 20 Hz sensor data. The buggy config's
"30 Hz" was produced by forced predict-only timeout cycles. Adding predict_to_current_time: true gives a
genuine, evenly spaced 30 Hz.
