# Debug & Prompt Log

## 1. AI tools used
- **Claude Code** (Anthropic, model Claude Opus 5.5) in the terminal, with permission to read files and run
  ROS 2 commands on my machine (Ubuntu 22.04, ROS 2 Humble).
- I used it as a pair-programmer: it analysed the brief and starter files, ran the nodes, and proposed fixes;
  I asked it to explain every change, and I verified every result with ROS 2 CLI tools before accepting it.

## 2. Initial prompts
1. *"This is an assignment from GreenSwip, I haven't read it, I've provided the resources. First explain the
   assignment, then we will do it together. I don't want to vibe code — I want to learn what, how and why."*
2. *"Explain all the provided scripts first, then correct the bugs and give the reasoning for each."*
3. *"You fix and write everything, just tell me what you are doing and why."*

## 3. AI mistakes / hallucinations found, and how they were caught

### Module A
| # | What the AI claimed / did | What actually happened | How it was caught |
|---|---|---|---|
| A-1 | Predicted that the buggy EKF would print a *"could not obtain transform from imu_link"* warning in the terminal. | `ekf_node` (robot_localization 3.5.5, Humble) printed **nothing** and reported 30 Hz and "functioning properly" in `/diagnostics`. The TF failures only appear in the debug stream. | Ran it and read the console; then re-ran with `-p debug:=true -p debug_out_file:=...` and counted messages (`232× Could not transform measurement into base_footprint. Ignoring...`). |
| A-2 | First fix raised `sensor_timeout` 0.01 → 0.1 and assumed the rate would stay at 30 Hz. | Rate dropped to **19.96 Hz** with uneven 33/67 ms gaps (std dev 0.0167 s). The original "30 Hz" had been produced by the bug itself: forced predict-only *Sensor timeout!* cycles. | `ros2 topic hz /odometry/filtered` min/max/std-dev, compared with the 64 `Sensor timeout!` lines in the before-debug log. Fixed properly with `predict_to_current_time: true` (verified: 30.000 Hz, std dev 0.00018 s). |

## 4. How runtime errors were isolated and verified

### Module A — method
1. **Baseline first, unchanged files** — recorded console, `ros2 topic hz`, `tf2_echo odom base_link`
   (`docs/module_a_measurements.md`).
2. **Don't trust "no warnings"** — the console was silent but `tf2_echo` showed yaw = 0.021 rad while the
   robot was at the top of a 2 m circle (true heading ≈ π). So the filter was wrong *silently*.
3. **Turn on the filter's own debug output** and count distinct messages (`sort | uniq -c`) → three root causes:
   missing `base_link → imu_link` TF, zero twist covariances (indices 6/7/11), sensor timeouts.
4. **Read the data source** (`mock_sensors.py`): odom orientation never set → quaternion (0,0,0,0) fused as yaw.
5. **Fix one thing at a time and re-measure** (that is how A-2 was found).
6. **Verify numerically**: max yaw step 0.0067 rad and max position step 0.0134 m between consecutive messages
   (= expected motion in 33 ms → no jumps); EKF yaw matches circle geometry; `view_frames` shows the full tree.
