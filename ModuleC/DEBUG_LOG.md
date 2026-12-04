# Module C — Debugging & Engineering Log (Nav2 Configuration & Simple Commander Interrupt)

Target Vehicle: Ackermann-steered rectangular vehicle (`0.8 m` length × `0.6 m` width, `1.2 m` minimum turning radius)  
Environment: Ubuntu 22.04 + ROS 2 Humble (`/opt/ros/humble`) + RViz2  
Modified Files: [`nav2_params_snippet.yaml`](./nav2_params_snippet.yaml), [`nav2_commander_task.py`](./nav2_commander_task.py), [`mock_nav2_server.py`](./mock_nav2_server.py)

---

## 1. Evidence Index (All Logs, Plots, Screenshots & Videos)

Every claim in this log maps directly to an artifact stored under [`evidence/`](./evidence/):

| # | Evidence File | Stage | Purpose / Why It Was Taken | Key Outcome |
|---|---|---|---|---|
| 1 | [`evidence/starter_files/`](./evidence/starter_files/) | Baseline | Preserve original unmodified `nav2_params_snippet.yaml` and `nav2_commander_task.py` | Baseline diff reference |
| 2 | [`evidence/module_c_validation.log`](./evidence/module_c_validation.log) | Stage 1 | Verify YAML syntax and `BasicNavigator` Python import after installing Nav2 packages | `YAML OK`, `BasicNavigator import OK` |
| 3 | [`evidence/yaml_plugin_validation.log`](./evidence/yaml_plugin_validation.log) | Stage 1 (Final) | Verify `controller_plugins`, `planner_plugins`, and `local_costmap` frame/footprint keys | All Nav2 plugin & costmap keys valid |
| 4 | [`evidence/commander_cancel_test.log`](./evidence/commander_cancel_test.log) | Stage 2 | Verify `/pause_nav=True` triggers `cancelTask()` once `ros_sleep()` replaced `time.sleep()` | `Waypoint mission was canceled` |
| 5 | [`evidence/server_side_cancel.log`](./evidence/server_side_cancel.log) | Stage 2 | Verify server receives cancellation callback via `Future`-backed timer | `GOAL CANCELLED!` logged |
| 6 | [`evidence/mock_nav2_server.log`](./evidence/mock_nav2_server.log) & [`evidence/commander_run.log`](./evidence/commander_run.log) | Stage 3 | Confirm waypoint run succeeds after fixing `UnboundLocalError` on `yaw` | All 3 old waypoints reached |
| 7 | [`evidence/old_waypoint.png`](./evidence/old_waypoint.png), [`before_rviz_unrotated_footprint_turn.png`](./evidence/before_rviz_unrotated_footprint_turn.png), [`before_rviz_old_waypoints_east.png`](./evidence/before_rviz_old_waypoints_east.png), [`old_waypoint_traversal.mkv`](./evidence/old_waypoint_traversal.mkv) | Stage 4 (Before) | Document RViz2 behavior before footprint-rotation & turning-radius fixes | Arrow turned `90°`, but green rectangle stayed horizontal & TF froze at `(0,0)` |
| 8 | [`evidence/before_footprint_unrotated.log`](./evidence/before_footprint_unrotated.log) & [`evidence/before_footprint_vs_yaw.png`](./evidence/before_footprint_vs_yaw.png) | Stage 4 (Before) | Quantify unrotated footprint bug (`yaw=89.0°` vs `dx=0.800m, dy=0.600m`) | Proved polygon was only translated, not rotated |
| 9 | [`evidence/after_footprint_rotated.log`](./evidence/after_footprint_rotated.log) & [`evidence/after_footprint_vs_yaw.png`](./evidence/after_footprint_vs_yaw.png) | Stage 4 (After) | Measure rotated `0.8m × 0.6m` footprint along `(2,0)->(4,2)->(2,4)` Ackermann path | `9.996 Hz` footprint; edges stay `0.600m × 0.800m` while AABB rotates |
| 10 | [`evidence/before_vs_after_footprint_turn.png`](./evidence/before_vs_after_footprint_turn.png) | Stage 4 (Compare) | Side-by-side comparison of sharp `1m` unrotated run vs smooth `≥1.2m` rotated run | Clear visual proof of both fixes |
| 11 | [`evidence/abort_latency_and_heading_profile.png`](./evidence/abort_latency_and_heading_profile.png) | Stage 4 & 5 | Plot 1:1 pose-vs-footprint heading alignment & instant motion halt on `/pause_nav=True` | `0°` heading error; immediate stop at `(2.95m, 0.68m)` |
| 12 | [`evidence/paired_completion_commander.log`](./evidence/paired_completion_commander.log) & [`evidence/paired_completion_server.log`](./evidence/paired_completion_server.log) | Final Verification | Same-run paired logs of full 3-waypoint mission with feedback & clean exit | `Waypoint mission succeeded` (`1/3 -> 2/3 -> 3/3`) |
| 13 | [`evidence/paired_abort_commander.log`](./evidence/paired_abort_commander.log) & [`evidence/paired_abort_server.log`](./evidence/paired_abort_server.log) | Final Verification | Same-run paired logs of mid-run `/pause_nav=True` abort at waypoint 2 | Aborted in **`~118 ms`** (`GOAL CANCELLED!`, `Halted at waypoint 2.`) |
| 14 | [`evidence/rviz_topics_and_tf_check.log`](./evidence/rviz_topics_and_tf_check.log) | Final Verification | Confirm live RViz2 topic rates & TF after adding 10 Hz marker/path re-publish | Footprint `9.994 Hz`, Markers `10.008 Hz`, TF `map->base_footprint` rotating |
| 15 | [`evidence/updated_waypoints.png`](./evidence/updated_waypoints.png), [`updated_waypoint_traversal.mkv`](./evidence/updated_waypoint_traversal.mkv), [`waypoint_cancellation_demo.mkv`](./evidence/waypoint_cancellation_demo.mkv) | Final Visual Proof | RViz2 screenshot & video recordings of final waypoints, rotating footprint, TF, & `/pause_nav` abort | All 3 green spheres, `/plan`, TF, and rotating polygon verified live |

---

## 2. AI-Assisted Workflow & Mistakes / Hallucinations Caught

- **How AI Was Used (Workflow):**
  1. After reading the assignment brief twice, I first used **ChatGPT** to refresh the underlying Nav2 concepts before jumping into the starter files.
  2. During implementation and debugging, I worked through the issues myself, using **ChatGPT** for hints when stuck and diagnosing the errors it uncovered rather than blindly copy-pasting code.
  3. I saved all terminal logs, RViz2 screenshots, and screen recordings from each attempt in a dedicated [`evidence/`](./evidence/) folder.
  4. Once my fixes, logs, and screenshots were collected, I used **Antigravity** to independently verify everything end-to-end, catch remaining runtime/kinematic gaps, plot the before/after data, and compile this debug log cleanly to save time.
- **Specific AI Mistakes / Hallucinations Identified & Corrected:**
  1. **`cost_travel_multiplier` in `SmacPlannerHybrid`:** Initial AI-generated YAML included `cost_travel_multiplier`, which belongs to `SmacPlanner2D`. Cross-checking ROS 2 Humble `nav2_smac_planner` plugin parameters confirmed `SmacPlannerHybrid` uses `cost_penalty` instead.
  2. **Missing plugin lists & costmap frame keys in `nav2_params_snippet.yaml`:** Initial snippet omitted `controller_plugins: ["FollowPath"]`, `planner_plugins: ["GridBased"]`, and `global_frame` / `robot_base_frame` / `rolling_window` / `resolution` under `local_costmap`.
  3. **`asyncio.sleep()` inside ROS 2 Humble action callback:** Suggested `await asyncio.sleep(0.1)` failed at runtime with `RuntimeError: no running event loop` under `rclpy.spin()`, requiring a ROS timer + `rclpy.task.Future` cooperative wait (`ros_sleep`).
  4. **Unrotated footprint & Ackermann-infeasible waypoints:** Initial mock simulation fixed only the `/simulated_nav_pose` arrow orientation while leaving the rectangular `PolygonStamped` axis-aligned and testing a sharp `1.0 m` `90°` corner `(1,0)->(2,0)->(2,1)` that violates the `1.2 m` minimum turning radius.

---

## 3. Chronological Debugging Journey (Problems → Iterative Fixes → Final Solution)

### Stage 1 — Environment Setup & Nav2 Configuration (`nav2_params_snippet.yaml`)
- Problem identified: `nav2_simple_commander` and `nav2_msgs` were missing from the environment, and [`evidence/starter_files/nav2_params_snippet.yaml`](./evidence/starter_files/nav2_params_snippet.yaml) had blank `plugin:` fields and a circular `robot_radius: 0.22` (radius `0.22 m` under-sizes a `0.8 m × 0.6 m` vehicle whose corners lie at $\sqrt{0.4^2 + 0.3^2} = 0.50\text{ m}$).
- Initial fix and revision:
  - Installed `ros-humble-nav2-simple-commander`, `ros-humble-nav2-msgs`, and Nav2 core packages.
  - Configured `RegulatedPurePursuitController` (`use_rotate_to_heading: false`, `allow_reversing: false`, `regulated_linear_scaling_min_radius: 1.2`), `SmacPlannerHybrid` (`motion_model_for_search: "DUBIN"`, `minimum_turning_radius: 1.2`, `allow_unknown: false`), and rectangular `footprint: "[[-0.4, -0.3], [-0.4, 0.3], [0.4, 0.3], [0.4, -0.3]]"`.
  - Removed hallucinated `cost_travel_multiplier` (kept `cost_penalty: 2.0`), then later added missing `controller_plugins: ["FollowPath"]`, `planner_plugins: ["GridBased"]`, and `local_costmap` frame/resolution parameters.
- Evidence: [`evidence/module_c_validation.log`](./evidence/module_c_validation.log), [`evidence/yaml_plugin_validation.log`](./evidence/yaml_plugin_validation.log).

---

### Stage 2 — Mid-Run `/pause_nav` Cancellation Blocked (`mock_nav2_server.py` & `nav2_commander_task.py`)
- Problem identified: Calling `/pause_nav` (`True`) triggered `navigator.cancelTask()`, yet the mock server finished all 3 waypoints and returned `TaskResult.SUCCEEDED` instead of `TaskResult.CANCELED`. Additionally, `nav2_commander_task.py` spammed repeated warnings if `/pause_nav=True` was received multiple times.
- Root cause and iterative fixes:
  1. The supplied `mock_nav2_server.py` used blocking `time.sleep(0.1)` inside `async def execute_callback`, starving the single-threaded ROS executor so `cancel_callback` could not run mid-mission.
  2. Replacing `time.sleep(0.1)` with `await asyncio.sleep(0.1)` raised `RuntimeError: no running event loop` in ROS 2 Humble.
  3. Final concurrency fix: Implemented `await self.ros_sleep(0.1)` using `rclpy.task.Future` resolved by a `create_timer` callback, allowing `rclpy.spin()` to service `cancel_callback` immediately. In `nav2_commander_task.py`, attached the `/pause_nav` subscription directly to `BasicNavigator` (so `navigator.isTaskComplete()` spins it) and added edge-triggered logging on `False -> True`.
- Evidence: [`evidence/commander_cancel_test.log`](./evidence/commander_cancel_test.log), [`evidence/server_side_cancel.log`](./evidence/server_side_cancel.log).

---

### Stage 3 — Fixed Pose Arrow & `UnboundLocalError` Crash (`mock_nav2_server.py`)
- Problem identified: In the initial RViz2 recording, the red `/simulated_nav_pose` arrow stayed pointed along `+X` even while moving North toward waypoint 3 because `pose_msg.pose.orientation` was left at default zeros.
- Intermediate failure: When adding `yaw = math.atan2(ty - self.ry, tx - self.rx)`, assigning the quaternion **before** computing `yaw` caused an `UnboundLocalError` inside `execute_callback`, making `nav2_commander_task.py` immediately fail with `[ERROR] [basic_navigator]: Waypoint mission failed.`
- Fix: Moved `yaw = math.atan2(...)` above the quaternion assignment (`z = math.sin(yaw / 2.0)`, `w = math.cos(yaw / 2.0)`), validated with `py_compile`, and confirmed all 3 waypoints completed cleanly.
- Evidence: [`evidence/mock_nav2_server.log`](./evidence/mock_nav2_server.log), [`evidence/commander_run.log`](./evidence/commander_run.log).

---

### Stage 4 — Unrotated Rectangular Footprint, Sharp `1 m` Turn & Frozen TF (Major Revision)
- Problems identified in RViz2 and logs:
  1. **Unrotated Footprint:** In [`before_rviz_unrotated_footprint_turn.png`](./evidence/before_rviz_unrotated_footprint_turn.png) and [`evidence/before_footprint_unrotated.log`](./evidence/before_footprint_unrotated.log), the pose arrow rotated to `yaw = 89.0°` (pointing straight North/downward in the camera view), while the green 0.8 m × 0.6 m rectangle stayed horizontal (dx = 0.800 m, dy = 0.600 m) because `publish_footprint()` only added `(self.rx, self.ry)` without rotating by yaw.
  2. **Ackermann-Infeasible Waypoints:** Waypoints `(1.0, 0.0) -> (2.0, 0.0) -> (2.0, 1.0)` had only a `1.0 m` leg and an instantaneous `90°` turn with `yaw = 0°` on every waypoint, violating the `1.2 m` minimum turning radius.
  3. **Frozen TF:** `base_footprint` TF stayed fixed at `(0, 0)` in RViz2.
- Fixes applied:
  - Stored `self.ryaw` on `MockNav2Server` and applied a 2D rotation matrix in `publish_footprint()`:
    `x' = rx + x*cos(ryaw) - y*sin(ryaw)`, `y' = ry + x*sin(ryaw) + y*cos(ryaw)`.
  - Replaced exponential teleport stepping with Ackermann rate-limited steering (`speed = 0.5 m/s`, `min_radius = 1.2 m`, `max_omega = speed / 1.2`), added `map -> odom -> base_footprint` TF, `/plan` (`nav_msgs/Path`), `FollowWaypoints.Feedback`, `missed_waypoints` on cancel, and `ExternalShutdownException` cleanup.
  - Updated `nav2_commander_task.py` waypoints to `(2.0, 0.0, 0°)` → `(4.0, 2.0, 90°)` → `(2.0, 4.0, 180°)` (`≥ 2.0 m` spacing with tangent headings).

![Before vs After Footprint Rotation and Ackermann Path](./evidence/before_vs_after_footprint_turn.png)

![Heading Alignment and Abort Halt Profile](./evidence/abort_latency_and_heading_profile.png)

- Evidence: [`evidence/before_footprint_vs_yaw.png`](./evidence/before_footprint_vs_yaw.png), [`evidence/after_footprint_vs_yaw.png`](./evidence/after_footprint_vs_yaw.png), [`evidence/after_footprint_rotated.log`](./evidence/after_footprint_rotated.log), [`evidence/before_vs_after_footprint_turn.png`](./evidence/before_vs_after_footprint_turn.png), [`evidence/abort_latency_and_heading_profile.png`](./evidence/abort_latency_and_heading_profile.png).

---

### Stage 5 — RViz2 Waypoint Marker Visibility Fix (`mock_nav2_server.py`)
- Problem identified: After updating the waypoints, the vehicle and rotated footprint moved in RViz2, but the 3 green waypoint spheres did not appear when RViz2 connected after the mission started.
- Root cause and fix: `marker_pub.publish(markers)` and `plan_pub.publish(path)` were called only once at the start of `execute_callback` using `VOLATILE` QoS. Cached `self.latest_markers` (with `ns='waypoints'`, `scale=0.35`) and `self.latest_path`, and re-published both at `10 Hz` inside `publish_footprint()`.

![Final RViz2 View Showing Rotated Footprint, Moving TF, Plan, and 3 Waypoint Spheres](./evidence/updated_waypoints.png)

- Evidence: [`evidence/updated_waypoints.png`](./evidence/updated_waypoints.png), [`evidence/rviz_topics_and_tf_check.log`](./evidence/rviz_topics_and_tf_check.log), [`evidence/updated_waypoint_traversal.mkv`](./evidence/updated_waypoint_traversal.mkv), [`evidence/waypoint_cancellation_demo.mkv`](./evidence/waypoint_cancellation_demo.mkv).

---

## 4. Final Before vs. After Verification Summary

| Metric | Before Final Fixes | After Final Fixes | Evidence |
|---|---|---|---|
| Footprint rotation at turns | Stuck axis-aligned (`dx=0.800m, dy=0.600m` at `yaw=89.0°`) | Rotates 1:1 with `ryaw`; edges stay `0.600m × 0.800m` (`AABB` `0.913×0.991` at `51.4°`) | [`before_footprint_unrotated.log`](./evidence/before_footprint_unrotated.log) vs [`after_footprint_rotated.log`](./evidence/after_footprint_rotated.log) |
| Footprint & marker publish rate | Footprint `0 Hz` during old `time.sleep()`; markers one-shot | Footprint **`9.994 Hz`**, Markers **`10.008 Hz`** continuously | [`rviz_topics_and_tf_check.log`](./evidence/rviz_topics_and_tf_check.log) |
| 3-waypoint mission | Sharp `1.0 m` `90°` corner (`(1,0)->(2,0)->(2,1)`) | Smooth Ackermann curve `(2,0,0°)->(4,2,90°)->(2,4,180°)` (`TaskResult.SUCCEEDED`) | [`paired_completion_commander.log`](./evidence/paired_completion_commander.log), [`paired_completion_server.log`](./evidence/paired_completion_server.log) |
| Mid-run `/pause_nav=True` abort | Ignored under `time.sleep()` | Aborted at WP2 in **`~118 ms`** (`1796422408.292s -> 1796422408.409s`); vehicle halts at `(2.95m, 0.68m)` | [`paired_abort_commander.log`](./evidence/paired_abort_commander.log), [`paired_abort_server.log`](./evidence/paired_abort_server.log) |

---

## 5. Prerequisites & Quick Run Commands (Module C)

Install required ROS 2 Humble & Nav2 packages (once):

```bash
sudo apt update && sudo apt install -y \
  ros-humble-nav2-simple-commander ros-humble-nav2-msgs \
  ros-humble-nav2-regulated-pure-pursuit-controller ros-humble-nav2-smac-planner \
  ros-humble-nav2-costmap-2d ros-humble-tf2-ros ros-humble-rviz2 python3-yaml
```

Run the solution:

```bash
# Terminal 1: Mock Nav2 Server
source /opt/ros/humble/setup.bash && python3 mock_nav2_server.py

# Terminal 2: RViz2 (Fixed Frame: map | Displays: Grid, TF, Polygon /local_costmap/published_footprint,
#                  MarkerArray /nav2_visual_markers, Pose /simulated_nav_pose, Path /plan)
source /opt/ros/humble/setup.bash && rviz2

# Terminal 3: 3-Waypoint Simple Commander Mission
source /opt/ros/humble/setup.bash && python3 nav2_commander_task.py

# Terminal 4 (optional mid-run abort test):
source /opt/ros/humble/setup.bash && ros2 topic pub --once /pause_nav std_msgs/msg/Bool "{data: true}"
```

## 6. Personal Reflection (Plain-Word Notes)

This section is written in my own words to note what I actually picked up while debugging Module C, what I would change if starting over, and what remains unverified on a real robot stack.

### Concepts Learned & Key Takeaways
By completing this debugging module from start to finish, I built hands-on understanding of:
- **Global planning vs. local control for Ackermann steering:** `SmacPlannerHybrid` (`DUBIN` forward-only arcs, `minimum_turning_radius: 1.2`, `allow_unknown: false`) paired with `RegulatedPurePursuitController` (`use_rotate_to_heading: false`, `allow_reversing: false`).
- **Costmap footprint geometry:** Why a `0.22 m` circular `robot_radius` misses the `0.50 m` corners of a `0.8 m × 0.6 m` vehicle, and how a 4-point polygon footprint rotates in 2D with heading `yaw`.
- **ROS 2 Actions & Simple Commander (`BasicNavigator`):** Executing a `FollowWaypoints` goal in the `map` frame, attaching `/pause_nav` directly to `BasicNavigator` so `isTaskComplete()` spins it, and aborting cleanly with `cancelTask()`.
- **ROS 2 `rclpy` async execution & RViz2 visibility:** Why blocking `time.sleep()` starves cancellation, why `asyncio.sleep()` fails without a running loop in Humble (`Future` + ROS timer fixes both), and why RViz2 misses one-shot `MarkerArray` publishes unless re-published or cached.
The biggest surprise was how many silent failures happen when you only look at RViz2 or a single terminal. Early on, `/pause_nav` looked wired up correctly in the commander, yet the mock server kept driving through all three waypoints because `time.sleep(0.1)` froze the single-threaded ROS executor. Switching to `asyncio.sleep()` failed in Humble with a missing event-loop error, so using a ROS timer backed by a `Future` (`ros_sleep`) taught me how `rclpy` actually schedules async callbacks. I also saw firsthand how easy it is to fix one visual cue (making the pose arrow rotate) and miss another (the rectangular footprint polygon staying horizontal until rotated by `ryaw` too), and why RViz2 misses one-shot `MarkerArray` messages if it subscribes a second after the mission starts.

### What I would do differently
First, I would design the test waypoints around the 1.2 m Ackermann turning radius from the start instead of testing a tight 1.0 m right-angle corner first. Second, I would capture server and commander logs from the exact same run from day one—my earlier cancel logs came from two separate runs, which I only caught and replaced with paired logs later. Third, I would verify plugin list keys (`controller_plugins`, `planner_plugins`) and costmap frame parameters earlier rather than letting the mock server's simpler YAML reads hide them.

### Where I am still unsure
Because the assignment runs against `mock_nav2_server.py` without a live map server, LiDAR costmap, or the C++ `planner_server` and `controller_server` lifecycle nodes running, I have only verified `nav2_params_snippet.yaml` by loading it with PyYAML, checking parameter names against the installed Humble Nav2 plugin packages, and reading the footprint/plugin fields in the mock server. I have not yet observed how `SmacPlannerHybrid` and `RegulatedPurePursuitController` behave together at runtime on a real or Gazebo map with actual obstacles, inflation tuning, and localization drift.
