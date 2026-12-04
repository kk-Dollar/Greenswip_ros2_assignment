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

### Module B
| # | What the AI claimed / did | What actually happened | How it was caught |
|---|---|---|---|
| B-1 | Wrote a test harness `cd … && export ROS_DOMAIN_ID=77 && python3 record.py &` and launched the node afterwards. | The recorder received **0 messages** and the override was never seen by the node: the trailing `&` backgrounded the whole `&&` chain in a subshell, so `ROS_DOMAIN_ID` was only exported for the recorder — the two processes were on different DDS domains. | Node log had no "MANUAL OVERRIDE" line and the recorded JSON was empty; re-ran with `export` as a separate statement. |
| B-2 | First watchdog design: 0.4 s timeout checked at 20 Hz, described as "within 0.5 s". | Measured 450 ms last-frame → zero: compliant but only 50 ms margin, which scheduling jitter during screen recording could exceed. | Recorded `/cmd_vel` arrival times. Lowered timeout to 0.3 s → measured 350 ms. |
| B-3 | Initial shutdown code called `node.publish_stop()` in `finally` after Ctrl-C. | Ctrl-C produced a `KeyboardInterrupt` traceback inside `destroy_node()` (rclpy had already started shutting down). | Seen in launch output; guarded shutdown with `try/except (Exception, KeyboardInterrupt)` + `rclpy.try_shutdown()`. |

### Module C
| # | Issue | What actually happened | How it was caught / verified |
|---|---|---|---|
| C-1 | Common generated Simple Commander code starts with `navigator.waitUntilNav2Active()` (as in Nav2 tutorials). | Reading the installed `robot_navigator.py`: it polls `amcl/get_state` then `bt_navigator/get_state` in an unbounded loop. The mock provides neither → infinite hang. Not called; `followWaypoints()` already waits for the action server. | Source inspection of `/opt/ros/humble/.../nav2_simple_commander/robot_navigator.py`. |
| C-2 | AI flagged a *suspected* concurrency problem in the provided `mock_nav2_server.py` while reading it. | Confirmed by experiment: abort did nothing (robot reached all 3 waypoints, result SUCCEEDED, `cancelTask()` blocked 3.9 s). Single-threaded executor starved by `time.sleep()` in `execute_callback`. | Timestamped logs of server + commander with `/pause_nav` published 3.5 s into the mission; re-test after fix: cancel in 72 ms, result CANCELED in 174 ms. |
| C-3 | Plugin names are easy to hallucinate (`::` vs `/`, wrong package names). | Verified in the installed plugin XML: RPP registers as `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`, Smac Hybrid as `nav2_smac_planner/SmacPlannerHybrid`; parameter names checked with `strings` on the installed libraries; costmap parses `footprint` with `makeFootprintFromString` (string format). | `grep` on `/opt/ros/humble/share/*/…xml`, `strings` on `.so` files. |
| C-4 | First version of the Ctrl-C cleanup (`executor.shutdown(); node.destroy_node()` after catching one `KeyboardInterrupt`). | Still printed a traceback: `ros2 launch` forwards a second SIGINT that lands inside `destroy_node()`. | Launch output; guarded cleanup, then checked all three launch files shut down with 0 tracebacks. |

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

### Module B — method
1. **Looked at the data before writing control code**: sampled the target centroid every second of the video
   (x = 140 → 320 (centred 4–7 s) → 602 → 168 → 307 px) to know which segments test the deadband and turn slow-down.
2. **Black-box test node** (`record.py`, not part of the repo): subscribes `/cmd_vel` with arrival timestamps,
   publishes `/manual_override` True at t = 5 s and False at t = 7 s, lets the video end.
3. **Checked each requirement numerically** from the recording: max |v|/|ω|, ω inside deadband, v during hard turns,
   override latency and all-zero during override, last-frame → zero latency.

### Module C — method
1. Read the mock server before running it to know which topics/actions it uses and what it logs.
2. Ran the **unmodified** mock with the completed commander and published `/pause_nav` mid-run, with timestamped logs
   from both processes → proved the abort was impossible, not a commander bug.
3. Fixed the executor model, re-ran the identical experiment, and measured cancel latency; also counted footprint
   positions published during motion with a small subscriber.
4. Ran a full mission without pause to confirm the success path still works (all 3 waypoints, SUCCEEDED).
