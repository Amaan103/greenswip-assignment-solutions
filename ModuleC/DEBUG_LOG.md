# Module C — Nav2 Configuration & Simple Commander Interrupt

## Assignment Objective

Configure the supplied Nav2 parameters for the Ackermann vehicle, implement a
three-waypoint mission using Nav2 Simple Commander, and demonstrate live
navigation cancellation through `/pause_nav`.

Vehicle constraints:
- Length: 0.8 m
- Width: 0.6 m
- Minimum turning radius: 1.2 m
- Steering: Ackermann

## AI-Assisted Workflow

AI assistant used: ChatGPT.

Initial workflow:
1. Reviewed the assignment requirements and provided Module C files.
2. Identified the missing Nav2 dependencies in the ROS environment.
3. Installed the required Nav2 packages for ROS 2 Humble.
4. Prepared an initial YAML configuration for the required planner,
   controller, and rectangular footprint.
5. Began implementation of the Simple Commander waypoint mission and
   `/pause_nav` interrupt.

## Environment Setup

ROS distribution: ROS 2 Humble

Initial environment issue:
- `nav2_simple_commander` was not available.
- `nav2_msgs` was not available.

Resolution:
- Installed the required Nav2 packages using the ROS 2 Humble package names.

## Configuration Progress

The initial configuration specifies:

- Controller: Regulated Pure Pursuit
- Planner: Smac Hybrid
- Minimum turning radius: 1.2 m
- Unknown-space planning: disabled
- Local costmap footprint: rectangular, 0.8 m × 0.6 m

The footprint assumes the vehicle reference point is at the geometric centre.

## Tests and Evidence

### Test 1 — Mock server configuration loading

Command:
`python3 mock_nav2_server.py`

Observed output:

- Active Planner: `nav2_smac_planner/SmacPlannerHybrid`
- Active Controller:
  `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`
- Active Footprint:
  `[[-0.4, -0.3], [-0.4, 0.3], [0.4, 0.3], [0.4, -0.3]]`

Result:
The mock server successfully loaded the YAML and reported the expected
planner, controller, and footprint values.

Scope of verification:
This test confirms that the mock server can read the configuration.
It does not yet prove that a full Nav2 stack has loaded or validated
all planner and controller parameters.

## Technical Issues and Verification Notes

- The initial ROS environment lacked the required Nav2 packages.
- The provided YAML contained incomplete plugin fields and used a circular
  robot radius instead of the required rectangular footprint.
- The initial configuration was generated with AI assistance and must be
  checked against the installed ROS 2 Humble plugin documentation and
  runtime behaviour before being considered fully validated.

No full navigation or interrupt test has been completed at this stage.

## Remaining Work

- Validate the YAML parameters against ROS 2 Humble Nav2 plugins.
- Complete and syntax-check `nav2_commander_task.py`.
- Run the mock server and Commander together.
- Verify the three-waypoint mission.
- Trigger `/pause_nav` during execution and verify cancellation.
- Capture terminal logs and RViz2 evidence.
- Update this log with actual failures, fixes, and test results.
- Complete the Module C README documentation.

### Configuration Review — Humble Plugin Parameters

Reviewed the configuration against ROS 2 Humble Nav2 plugin documentation.

Correction:
- Removed `cost_travel_multiplier` from the Smac Hybrid configuration.
- Retained `cost_penalty`, which is the Hybrid planner parameter.

Reason:
- `cost_travel_multiplier` belongs to the Smac 2D planner configuration.
- Smac Hybrid uses `cost_penalty` for its cost-aware search.

Next verification:
- YAML parsing
- Python compilation
- BasicNavigator import
- Mock server and waypoint execution

### Validation Test — 04 December 2026

Environment:
- ROS 2 Humble
- Nav2 packages installed under `/opt/ros/humble`

Checks performed:
- YAML loaded successfully with PyYAML.
- Planner plugin name and unknown-space setting checked.
- Rectangular footprint parsed as:
  `[-0.4, -0.3], [-0.4, 0.3], [0.4, 0.3], [0.4, -0.3]`
- Python compilation completed for the Commander and mock server.
- `BasicNavigator` and `TaskResult` imports succeeded.

Result:
All checks above passed.

Scope:
These checks validate syntax, imports, and selected configuration values.
They do not yet demonstrate waypoint execution or live cancellation.

### Interrupt Test 1 — Failure and Root-Cause Fix

Result: FAILED before the mock-server correction.

Observed:
- Commander received repeated `/pause_nav = True` messages.
- Commander called `cancelTask()`.
- Mock server continued reaching all three waypoints.
- Commander returned `TaskResult.SUCCEEDED` instead of `TaskResult.CANCELED`.

Root cause:
- The supplied mock server used blocking `time.sleep(0.1)` inside an
  asynchronous action execute callback.
- This blocked executor progress and delayed processing of the cancellation
  request, despite the callback checking `goal_handle.is_cancel_requested`.

Correction:
- Replaced blocking sleep with cooperative `await asyncio.sleep(0.1)`.
- Updated Commander logging to warn only on the False-to-True pause transition.

Verification pending:
- Re-run the mission and publish `/pause_nav = True` during execution.
- Confirm the server reports cancellation and the Commander returns
  `TaskResult.CANCELED`.

### Module C — Live cancellation test (passed)

- Started the mock FollowWaypoints action server and commander.
- Published `std_msgs/msg/Bool` with `data: true` on `/pause_nav` during waypoint execution.
- Commander logged the cancellation request and reported `Waypoint mission was canceled`.
- Mock server logged waypoint 1 completion followed by `GOAL CANCELED — RECOVERY TRIGGERED!`; it did not continue to waypoints 2 or 3.
- Earlier cancellation attempt failed because the mock server used blocking `time.sleep()` inside its async execute callback, preventing responsive cancellation. Replacing it with `asyncio.sleep()` exposed a ROS 2 Humble event-loop incompatibility (`RuntimeError: no running event loop`). The final fix uses a ROS timer-backed cooperative wait (`rclpy.task.Future`), allowing the executor to process cancellation.
- Evidence: `evidence/commander_cancel_test.log` and `evidence/mock_nav2_server.log`.
