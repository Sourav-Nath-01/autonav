# Navigation stack (`autonav_nav2_plugins` + `autonav_bringup`)

The last two packages make the robot actually drive somewhere. `autonav_nav2_plugins` wraps
the A\* search and the Pure Pursuit control law from `autonav_core` as Nav2 plugins;
`autonav_bringup` wires them, the localization stack and the simulation into one command.

Nav2 contributes the action servers, the lifecycle management, the behaviour tree and the
costmaps. Everything that decides *where to go* and *how to steer* is ours.

```mermaid
flowchart LR
    GOAL([goal pose]) --> BT["bt_navigator<br/><i>Nav2</i>"]
    BT -->|ComputePathToPose| PS["planner_server<br/><i>Nav2</i>"]
    PS --> ASTAR["<b>AStarGlobalPlanner</b><br/>autonav::AStarPlanner"]
    GC[("global_costmap<br/>map + scan + inflation")] --> ASTAR
    ASTAR -->|"/plan"| BT

    BT -->|FollowPath| CS["controller_server<br/><i>Nav2</i>"]
    CS --> PP["<b>PurePursuitController</b><br/>autonav::PurePursuit"]
    LC[("local_costmap<br/>rolling, in odom")] --> PP
    TF[("TF map → odom → base_footprint<br/><i>our MCL + EKF</i>")] --> PP
    PP -->|"/cmd_vel"| SIM([Gazebo])
```

## `AStarGlobalPlanner`

Implements `nav2_core::GlobalPlanner`. Per `createPlan` call it copies the costmap's cost
array into a plain `autonav::CostGrid`, runs the search, smooths the result and converts
cells back to world poses.

Details that matter:

- **The costmap lock is held only while copying out of it**, not during the search. A 304×224
  costmap is ~68k cells, so the copy is cheap and the costmap stays available to other layers
  while A\* runs.
- **Failures map onto Nav2's exception types** (`StartOccupied`, `GoalOccupied`,
  `StartOutsideMapBounds`, `GoalOutsideMapBounds`, `NoValidPathCouldBeFound`) rather than
  returning an empty path. That is what lets the behaviour tree choose a recovery instead of
  failing the whole action.
- **A blocked goal is nudged, not rejected.** Inflation routinely covers a goal sent right
  against a rack, so the planner breadth-first searches for the nearest traversable cell
  within `goal_tolerance` and plans there. This has a constraint the config tests enforce:
  `goal_tolerance` must stay strictly below the controller's `xy_goal_tolerance`, because the
  robot stops at the nudged cell while the goal checker measures against the *original* goal.
  Get that backwards and the robot drives perfectly, then never reports success.
- **Cancellation is checked either side of the search, not inside it.** A full-costmap search
  takes single-digit milliseconds here, so the latency is irrelevant; a much larger map would
  want a cancellable search loop. This is a documented limitation, not an oversight.

`cost_weight` is the interesting parameter: step cost is
`distance * (1 + cost_weight * cell_cost / 252)`. At 0 you get the shortest path, hugging
inflated obstacles; at 3.0 (the default here) the path sits roughly centred in the 1.6 m
aisles for a few percent more length.

## `PurePursuitController`

Implements `nav2_core::Controller`. Each cycle it transforms the robot pose into the plan's
frame, expresses the plan in the robot frame, drops the part already behind the robot, and
hands that to `autonav::PurePursuit`.

- **The robot pose is transformed into the plan frame, not the plan into the robot frame.**
  One pose per cycle instead of N, and the result feeds the unit-tested
  `transformPlanToRobotFrame` helper directly.
- **Pruning the path behind the robot is not cosmetic.** The lookahead circle intersects the
  path at *every* crossing; without pruning it can latch onto a point the robot has already
  passed, which on a path that doubles back stalls the robot or drives it backwards.
- **`setSpeedLimit` rebuilds the controller** with a scaled cruise speed, and lowers the
  `min_linear_vel` floor alongside it — otherwise the floor would quietly override a speed
  limit set below it.
- The lookahead point and the local plan are published in the robot's own frame for RViz;
  TF resolves them, so no inverse transform is needed.

## Why `enable_stamped_cmd_vel: false` is pinned

Nav2 Jazzy publishes `geometry_msgs/Twist` on `/cmd_vel` by default, but the same code
publishes `TwistStamped` if `enable_stamped_cmd_vel` is true. The Gazebo bridge maps
`/cmd_vel` as plain `Twist`. If a future Nav2 flipped that default, the command would go onto
a topic nothing is listening to and **the robot would silently stop moving with nothing in the
logs to explain it**. The value is set explicitly and a config test asserts it.

## Measured results

`measure_navigation.py` sends a five-goal tour through the rack aisles via the
`NavigateToPose` action and scores it against Gazebo ground truth.

| Goal | Reached | Final error | Time | Plan | Drove | Cross-track RMSE | max | Min clearance |
|---|---|---|---|---|---|---|---|---|
| 1 → (9.5, 1.0) | yes | 0.279 m | 18.9 s | 8.51 m | 8.22 m | 1.2 cm | 4.6 cm | 0.93 m |
| 2 → (12.5, 4.0) | yes | 0.044 m | 15.6 s | 4.86 m | 4.72 m | 3.0 cm | 8.2 cm | 0.53 m |
| 3 → (1.2, 6.4) | yes | 0.234 m | 32.8 s | 12.17 m | 11.83 m | 2.1 cm | 6.5 cm | 0.55 m |
| 4 → (6.0, 6.4) | yes | 0.275 m | 13.0 s | 4.55 m | 4.34 m | 1.4 cm | 5.3 cm | 0.74 m |
| 5 → (1.0, 1.0) | yes | 0.227 m | 24.5 s | 9.13 m | 8.79 m | 3.3 cm | 10.5 cm | 0.50 m |

**5 of 5 goals reached.** Cross-track RMSE 2.2 cm, worst single excursion 10.5 cm. Closest
any LiDAR return came to the robot was 0.50 m, so nothing came near a collision. Planned
39.2 m and drove 37.9 m (0.97×) — slightly *under* the plan because the robot stops once it
is inside the goal tolerance rather than driving to the exact final pose.

Every goal was solved on the first plan: the log contains no goal nudging, no recovery
behaviours and no aborts.

### Reading the final-error column honestly

A mean final error of 21.2 cm sounds poor next to 2.2 cm of cross-track error, but it is
simply the configured tolerance showing up: `xy_goal_tolerance` is 0.25 m, so Nav2 declares
success as soon as the robot is within that radius and the controller stops. The figure is
measured against the *requested* goal using ground truth, so it also carries MCL's ~2 cm
error and a little stopping overshoot — which is why two goals land just past 0.25 m.

Tightening `xy_goal_tolerance` would shrink this number directly, at the cost of longer
approach times and more risk of the goal checker never being satisfied. Cross-track error is
the figure that actually describes the controller; the final error describes the tolerance.

## Reproducing

```bash
# everything in one command, headless (~1.7 GB; leaves ~1.2 GB free on a 5.7 GB laptop)
ros2 launch autonav_bringup autonav.launch.py

# with visuals
ros2 launch autonav_bringup autonav.launch.py rviz:=true
ros2 launch autonav_bringup autonav.launch.py gui:=true rviz:=true

# then either click "2D Goal Pose" in RViz, or run the benchmark
ros2 run autonav_bringup measure_navigation.py --ros-args -p use_sim_time:=true
```

`autonav.launch.py` staggers the three groups (simulation, then localization at +6 s, then
Nav2 at +14 s). That is not politeness: the localizers need the simulated clock and a first
scan before they publish TF, Nav2's costmaps need that TF to initialise, and starting three
heavy process groups at once is what pushes this laptop into swap.

## Tests

22 cases across the two packages, none of which need a running ROS graph:

- `test_conversions` (12) — cell↔world round trips, path headings including the
  duplicate-point case where `atan2(0, 0)` would silently snap a heading to east, and
  plan-to-robot-frame pruning including a path that doubles back.
- `test_astar_on_costmap` (8) — builds a real `nav2_costmap_2d::Costmap2D` and asserts our
  grid conventions agree with it **cell for cell**, that `cellToWorld` matches
  `Costmap2D::mapToWorld` to 1e-12 over every cell, that our cost constants still equal
  Nav2's, and that the planner routes through a wall's only gap, reports no path when sealed,
  buys clearance when `cost_weight` rises, and keeps smoothed paths off obstacles.
  This is where a silent bug would otherwise live: both types are "row-major with an origin",
  and a one-off in row order or the cell-centre offset would still produce a plausible path
  that is simply offset from the real obstacles.
- `test_plugin_loading` (2) — instantiates both plugins through pluginlib exactly as Nav2
  does, so a `plugins.xml` typo or a missing export fails here instead of as a bringup that
  comes up "healthy" and then rejects every goal.
- `test_bringup` (15, pytest) — both launch files build a `LaunchDescription`; every launched
  node has a parameter block; the plugin names match `plugins.xml`; `amcl` and
  `map_server` are absent so Nav2 cannot fight our localization for `map → odom`; frames are
  consistent; `robot_radius` really covers the footprint; `cmd_vel` stays unstamped; and the
  planner's goal nudge stays inside the controller's tolerance.

The last two of those caught real bugs during development — a `data_type: "LaserScanSensor"`
that should have been `"LaserScan"` (which failed costmap init, then the controller server,
then the whole lifecycle bringup, surfacing only as "Action server is inactive"), and the
`goal_tolerance` / `xy_goal_tolerance` inversion described above.

## Limitations

- Simulation only. No real robot, and the clean results lean on a Gazebo IMU with no gyro
  bias — see the discussion in [localization.md](localization.md#why-mcl-is-worse-than-the-ekf-here).
- The A\* search is not interruptible mid-search, so a cancel request waits for it to finish.
- `findClosestPoseIndex` picks the nearest plan pose by position alone, with no progress
  tracking. On a path that doubles back through the robot's current position the tie-break is
  arbitrary; the unit test documents the behaviour rather than claiming it is correct. A
  progress-aware index would fix it.
- The goal tour is five fixed poses in known-clear aisles. There is no dynamic-obstacle test,
  no narrow-doorway test, and no test of the recovery behaviours — they are configured but
  never exercised, because nothing in these runs failed.
- Only a circular footprint is configured. The robot is 0.40 × 0.30 m, so a polygon footprint
  would let it through tighter gaps than `robot_radius: 0.35` allows.
