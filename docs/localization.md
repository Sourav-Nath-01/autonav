# Localization stack (`autonav_localization`)

Three ROS 2 nodes wrap the algorithms from `autonav_core` and, between them, own the whole
`map → odom → base_footprint` transform chain.

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic"]
        WO["/wheel/odom<br/>50 Hz"]
        IMU["/imu<br/>100 Hz"]
        SCAN["/scan<br/>10 Hz, 360 beams"]
        GT["/ground_truth/odom"]
    end

    WO --> EKF["<b>ekf_node</b><br/>autonav::DiffDriveEkf"]
    IMU --> EKF
    EKF -- "TF odom → base_footprint" --> MCL
    EKF --> FILT["/odometry/filtered"]

    MAPY[("warehouse.yaml<br/>+ .pgm")] --> MS["<b>map_server_node</b>"]
    MS -- "/map (latched)" --> MCL
    SCAN --> MCL["<b>mcl_node</b><br/>autonav::ParticleFilter"]
    MCL -- "TF map → odom" --> TFOUT([TF tree])
    MCL --> POSE["/amcl_pose<br/>/particle_cloud"]

    GT -. "evaluation only" .-> BENCH["measure_localization.py"]
```

Each hop of the transform chain has exactly one owner, which is what keeps a localization
failure survivable:

| Transform | Owner | Meaning |
|---|---|---|
| `map → odom` | `mcl_node` | the correction between the drifting odometry frame and the map |
| `odom → base_footprint` | `ekf_node` | smooth, continuous dead reckoning |
| `base_footprint → base_link → sensors` | `robot_state_publisher` | the rigid robot model |

If MCL loses the robot, `map → odom` goes stale but `odom → base_footprint` stays smooth, so
the robot drifts rather than teleporting. Had the EKF published `map → base_footprint`
directly, every scan correction would have produced a visible jump.

## `ekf_node`

Fuses the wheel **twist** (`v`, `ω`) and the gyro yaw rate through the 5-state EKF
(`[x, y, θ, v, ω]`). It deliberately ignores the wheel **pose**.

That choice is the whole point. `autonav_description` hands the Gazebo diff-drive plugin a
wheel separation 4 % larger than the true one, so the plugin's integrated pose under-reports
in-place turns by about 12 %. Fusing that pose would copy the drift in; fusing the twist and
letting the gyro dominate the yaw rate removes it.

The variances encode that asymmetry rather than being hand-waved:

| Parameter | Value | Where it comes from |
|---|---|---|
| `gyro_variance` | `4e-6` | the URDF declares gyro stddev 0.002 rad/s, so σ² = 4e-6 |
| `wheel_linear_variance` | `4e-4` | linear odometry is sound; the wheel radius is calibrated |
| `wheel_angular_variance` | `2e-2` | deliberately pessimistic, ~70× the gyro, to hand yaw to the gyro |

A systematic 12 % scale error is a bias, not white noise, so no variance setting truly
"models" it. Inflating the wheel's angular variance does not make the filter correct in
theory — it makes the gyro win the yaw-rate argument, which is what fixes the symptom. That
distinction is worth stating plainly rather than presenting the tuning as principled.

## `mcl_node`

Runs the particle filter and publishes the map correction:

```
T_map→odom = T_map→base ⊕ inverse(T_odom→base)
```

where `T_map→base` is the filter's weighted-mean estimate and `T_odom→base` comes from TF at
the scan timestamp. Details that matter in practice:

- **`estimate()` is read before resampling.** At that moment the weights still carry the
  measurement, and augmented-MCL's freshly injected random particles are not yet in the set.
- **Motion gating.** A filter cycle runs only after 0.2 m or 0.2 rad of movement. A
  stationary robot learns nothing from repeated scans, and resampling on them would collapse
  the cloud's diversity for free.
- **The transform is post-dated** by `transform_tolerance` (0.2 s) and re-sent at 20 Hz, so a
  consumer looking up "now" between 10 Hz scans does not see a TF dropout.

## `map_server_node`

Loads the `map_server`-format YAML + PGM itself instead of depending on
`nav2_map_server`: one fewer heavyweight dependency, and the greyscale → occupancy decode
becomes unit-testable. The thresholding rule matches nav2 exactly, so a map loaded here and
the same map loaded by Nav2 agree cell for cell.

Writing that test surfaced a real bug in the generated map. `generate_world.py` emitted
`free_thresh: 0.25`, but the "unknown" grey it writes is 205, whose occupancy is exactly
`1 − 205/255 = 0.196`. Since the comparison is `occupancy < free_thresh`, all 8192 cells of
the band outside the warehouse — 12 % of the map — decoded as **free space**. Global
localization would have scattered particles outdoors and A\* would have been free to plan
through the exterior. The fix is `free_thresh: 0.196`, the conventional value chosen for
precisely this case, and `DecodeTrinary.AFreeThresholdOfQuarterWouldSwallowTheUnknownBand`
now pins the behaviour.

## Measured results

`measure_localization.py` drives a corner-heavy route through the rack aisles — the robot
stops and turns 90° in place at each waypoint — and compares three estimates against
Gazebo's ground truth, sampled at 10 Hz of simulated time.

Waypoint following closes the loop on ground truth on purpose: this measures *localization*,
not control. Tracking a path from an estimated pose is Pure Pursuit's job.

### Pose tracking from a known start

| Run | Estimator | Position RMSE | max | Heading RMSE | max |
|---|---|---|---|---|---|
| 1 lap, 80 s, 766 samples | wheel odometry | 193.3 cm | 298.9 cm | 11.23° | 19.55° |
| | EKF | **1.1 cm** | 2.4 cm | **0.18°** | 1.28° |
| | MCL | 2.5 cm | 6.3 cm | 0.27° | 1.03° |
| 4 laps, 303 s, 2990 samples | wheel odometry | 807.2 cm | 1419.2 cm | 12.72° | 22.45° |
| | EKF | **0.9 cm** | 2.3 cm | **0.16°** | 1.08° |
| | MCL | 2.3 cm | 5.9 cm | 0.25° | 1.17° |

Raw wheel odometry degrades without bound — 1.9 m of error after one lap, 8.1 m after four —
while both filtered estimates stay flat.

### Global localization (no initial guess)

Seeding particles uniformly over all free space:

| Window | Position RMSE | max | Heading RMSE | max |
|---|---|---|---|---|
| whole run, including the uniform prior | 62.9 cm | 807.9 cm | 13.64° | 177.11° |
| from t = 2 s, after the first update | **2.2 cm** | 5.2 cm | **0.23°** | 0.97° |

The filter settles inside 0.3 m after 1.0 s of motion and holds it for the remaining 150 s.
The alarming whole-run figures come entirely from the first ~1.5 s: before any measurement
update the "estimate" is the weighted mean of a cloud spread over the entire warehouse, which
is 7.2 m and 177° from the truth by construction, not by failure. A weighted mean is simply
the wrong summary of a multi-modal posterior — the right reading of those first samples is
"no opinion yet", and the convergence metric, not the RMSE, is what to judge.

**This needs 25000 particles, not the 3000 used for pose tracking.** At the 3000 ceiling the
filter never converged (545 cm RMSE, seed 42). The cause is the map: the rack layout is
almost symmetric under a 180° rotation about (5.0, 5.2) — `rack_a` maps onto `rack_c`,
`rack_b1` onto `rack_b2` — so the posterior stays genuinely bimodal until the robot sees
enough asymmetric structure (the pillar, the pallets, the partition, an end wall). This is
the same failure mode the offline `pf_benchmark` found, where every global-localization
failure landed on the symmetric twin pose. Because of it, global localization ships as a
separate `params/global_localization.yaml` that the launch file selects automatically.
KLD-sampling then collapses the count back toward `min_particles` once the posterior is
unimodal, so the 25000 ceiling is paid for only during the ambiguous opening seconds.

### Why MCL is *worse* than the EKF here

The EKF beats MCL in every table above, and that is a genuine result rather than a bug — but
it is an artefact of the simulator, not a reason to drop MCL.

Gazebo's IMU declares white noise and **no gyro bias**. With an unbiased gyro and a correctly
calibrated wheel radius, the EKF has no accumulating error source left, so it dead-reckons at
~1 cm even over 303 s and 20 waypoints. Real MEMS gyros have bias instability that integrates
into unbounded heading drift; that is the error MCL exists to bound, and this simulation
cannot exhibit it. Adding a `<bias_mean>` / `<bias_stddev>` to the IMU would make the
comparison representative, and is the honest next experiment.

What MCL demonstrably provides even here is the thing the EKF categorically cannot do:
recover an absolute pose with no initial guess, as the global-localization run shows. The EKF
has no mechanism for it at all — given a wrong initial pose it stays wrong forever.

So the claim this stack supports is **"MCL bounds error against a map and recovers from an
unknown start"**, not "MCL is more accurate than an EKF". The 355× RMSE improvement over raw
wheel odometry is the number worth quoting; a 2.3 cm vs 0.9 cm comparison against the EKF
would be reading noise in a simulator that cannot drift.

## Reproducing

```bash
# terminal 1 — headless sim (see scripts/run_sim.sh for the RAM-safe launcher)
bash scripts/run_sim.sh --no-rviz

# terminal 2 — localization
ros2 launch autonav_localization localization.launch.py
ros2 launch autonav_localization localization.launch.py global_localization:=true

# terminal 3 — the benchmark
ros2 run autonav_localization measure_localization.py --ros-args \
  -p use_sim_time:=true -p laps:=4 -p csv:=/tmp/localization.csv
```

`ekf:=false` reruns `ekf_node` with the gyro muted and the wheel rate fully trusted, which
reproduces raw wheel-odometry drift through the same code path — the baseline the tables
above measure against.

## Tests

27 GoogleTest cases in this package, on top of the 54 in `autonav_core`:

- `test_conversions` — quaternion ↔ yaw round trips, the flattened 6×6 covariance index
  arithmetic (where `θ` lands at index 5, not 2), grid round trips, and rejection of rotated
  or wrong-sized maps.
- `test_map_loader` — the trinary decode rule including the `free_thresh` regression above,
  PGM row flipping (row 0 of the grid is at the origin; row 0 of a PGM is at max y), P2 and
  P5 parsing, truncated and non-PGM images, YAML defaults and every rejection path, plus an
  assertion that the shipped warehouse map decodes to exactly 49884 free / 10020 occupied /
  8192 unknown cells.

Both suites run without a ROS graph, which is why they finish in under a second.

## Limitations

- Everything above is simulation. No real-robot data, and the headline EKF numbers depend on
  Gazebo's unbiased IMU as discussed.
- The map must be axis-aligned; `gridFromMsg` and `readMapYaml` reject a rotated origin
  rather than silently mis-transforming poses. Only `mode: trinary` and 8-bit PGMs are
  supported.
- MCL's reported pose is a weighted mean, so it is only meaningful once the posterior is
  unimodal. There is no "converged" flag on `/amcl_pose` for a consumer to check — a
  planner would currently have to infer it from the covariance.
- The particle count needed for global localization was found on one map with one seed. The
  3000-vs-25000 boundary is a measured data point, not a tuned threshold.
- `measure_localization.py` follows waypoints using ground truth, so it cannot run on real
  hardware as written.
