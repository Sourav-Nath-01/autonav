# AutoNav: a ROS 2 navigation stack built from scratch

A mobile-robot navigation stack in **modern C++17** whose core algorithms (sensor fusion, localization, planning,
control) are implemented from first principles rather than configured from off-the-shelf packages. Each algorithm is
unit-tested with GoogleTest, benchmarked, and documented with its maths and design decisions.

The algorithms live in a **ROS-independent library** (`autonav_core`). Thin ROS 2 nodes and Nav2 plugins wrap them,
so the maths can be tested in milliseconds without a simulator and reused on any robot base.

## Algorithms

| Component | Method | Docs |
|---|---|---|
| Sensor fusion | 5-state **EKF** (wheel odometry + IMU gyro), Joseph-form update, χ² outlier gating | [docs/ekf.md](docs/ekf.md) |
| Localization | **Monte Carlo Localization**: odometry motion model, likelihood-field sensor model (exact EDT), KLD-adaptive particle count, augmented-MCL kidnapped-robot recovery | [docs/particle_filter.md](docs/particle_filter.md) |
| Global planning | Cost-aware **A\*** on the Nav2 costmap: octile heuristic, no corner cutting, collision-checked smoothing | [docs/astar_planner.md](docs/astar_planner.md) |
| Path tracking | **Pure Pursuit** with adaptive lookahead, curvature/approach speed regulation, rotate-in-place | [docs/pure_pursuit.md](docs/pure_pursuit.md) |
| ROS 2 integration | EKF / MCL / map-server **nodes**, TF ownership, measured accuracy against Gazebo ground truth | [docs/localization.md](docs/localization.md) |

## Results so far

**86 tests** (81 GoogleTest + 5 pytest), including closed-loop and end-to-end scenarios, for example:
- the EKF holds heading error < 0.05 rad where wheel-only dead reckoning drifts > 0.4 rad (miscalibrated wheel base);
- A\* path costs match a reference Dijkstra to 1e-6 on 20 random costmaps (proves optimality);
- Pure Pursuit tracks an S-curve in closed loop with < 10 cm cross-track error.

Particle filter Monte Carlo benchmark (`pf_benchmark`, 20 random seeds per scenario):

| Scenario | Success | Median error | Particles at end | Time per update |
|---|---|---|---|---|
| Pose tracking | 20/20 | 1.0 cm | 300 | 0.6 ms |
| Global localization (no initial guess) | 16/20 | 1.7 cm | 500 | 1.1 ms |
| Kidnapped robot | 20/20 | 1.0 cm | 500 | 6.6 ms |

KLD-sampling cuts the per-update cost of global localization from 16 ms (fixed 8000 particles) to 1.1 ms with the same
accuracy. Global-localization failures all land on the 180°-symmetric twin pose of the test map. The analysis, and the
parameter changes that did *not* fix it, are in [docs/particle_filter.md](docs/particle_filter.md#failure-analysis-global-localization).

End-to-end in Gazebo, measured against ground truth over a corner-heavy route through the rack aisles
(`measure_localization.py`, 10 Hz sampling, 4 laps / 303 s / 2990 samples):

| Estimator | Position RMSE | max | Heading RMSE | max |
|---|---|---|---|---|
| raw wheel odometry | 807.2 cm | 1419.2 cm | 12.72° | 22.45° |
| EKF (wheel twist + gyro) | 0.9 cm | 2.3 cm | 0.16° | 1.08° |
| MCL (EKF + map correction) | 2.3 cm | 5.9 cm | 0.25° | 1.17° |

Wheel odometry degrades without bound — 1.9 m after one lap, 8.1 m after four — while both filtered
estimates stay flat, a **355× RMSE reduction**. From a completely unknown starting pose, MCL converges
to within 0.3 m after 1.0 s of motion and then tracks at 2.2 cm.

The EKF out-performing MCL here is an artefact worth naming rather than hiding: Gazebo's IMU has **no
gyro bias**, so dead reckoning has no accumulating error source and cannot drift. Real MEMS gyros do,
and that is the error MCL exists to bound. What MCL provides even in this simulation is the capability
an EKF categorically lacks — recovering an absolute pose with no initial guess. Full analysis, including
the particle-count requirement forced by the map's 180° symmetry, is in
[docs/localization.md](docs/localization.md#measured-results).

## Architecture

```mermaid
flowchart LR
    subgraph SIM["Gazebo Harmonic (diff-drive robot)"]
        W[wheel odometry]
        I[IMU]
        L[2D LiDAR]
    end
    W --> EKF["ekf_node<br/>odom → base_footprint"]
    I --> EKF
    L --> MCL["mcl_node<br/>map → odom"]
    EKF --> MCL
    G([goal pose]) --> P["A* planner<br/>Nav2 plugin"]
    MCL --> P
    P --> C["Pure Pursuit<br/>Nav2 plugin"]
    C -- cmd_vel --> SIM
```

| Package | Contents | Status |
|---|---|---|
| `autonav_core` | ROS-independent algorithms, unit tests, benchmark | ✅ done |
| `autonav_description` | URDF diff-drive robot (360° LiDAR, IMU, wheel odometry with a configurable calibration error, ground-truth pose), warehouse world and matching map generated from one source file | ✅ done |
| `autonav_localization` | EKF, MCL and map-server ROS 2 nodes (`tf2`, parameters, RViz particle cloud) + the ground-truth accuracy benchmark | ✅ done |
| `autonav_nav2_plugins` | A\* (`nav2_core::GlobalPlanner`) and Pure Pursuit (`nav2_core::Controller`) | 🔜 next |
| `autonav_bringup` | Launch files, Nav2 params, maps, `launch_testing` integration test | 🔜 |

## Build and test

### Core library only (no ROS needed)

```bash
sudo apt install cmake g++ libeigen3-dev libgtest-dev
cmake -S src/autonav_core -B build/core -DCMAKE_BUILD_TYPE=Release -DAUTONAV_BUILD_BENCHMARKS=ON
cmake --build build/core -j
ctest --test-dir build/core --output-on-failure
./build/core/pf_benchmark 20            # [seeds] [likelihood_exponent] [min_particles] [kld_err]
```

### Full stack (ROS 2 Jazzy, Ubuntu 24.04)

```bash
bash scripts/install_ros2_jazzy.sh      # ROS 2 Jazzy, Gazebo Harmonic, Nav2 (needs sudo)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

### Running the simulation and localizing

```bash
bash scripts/run_sim.sh                 # headless Gazebo + RViz, with a RAM preflight
bash scripts/run_sim.sh --gui           # add the Gazebo 3D window (~3.2 GB)
ros2 launch autonav_localization localization.launch.py
ros2 launch autonav_localization localization.launch.py global_localization:=true
ros2 run autonav_localization measure_localization.py --ros-args -p use_sim_time:=true
```

`run_sim.sh` exists because the Gazebo GUI plus an editor overcommits a 5.7 GB laptop: it refuses to
start when RAM is short and marks the simulation, not your editor, as the kernel's first OOM victim.

CI (GitHub Actions) builds the library and runs every test on each push.

## Repository layout

```
src/autonav_core/
  include/autonav_core/   public headers (one per algorithm)
  src/                    implementations
  test/                   GoogleTest suites + shared simulation helpers
  benchmarks/             Monte Carlo benchmark
src/autonav_description/  URDF robot, warehouse world + matching map, sim launch
src/autonav_localization/ EKF / MCL / map-server nodes, params, accuracy benchmark
docs/                     maths, design decisions and limitations per algorithm
scripts/                  environment setup and the RAM-safe simulation launcher
```

## References

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005: motion/sensor models, MCL, augmented MCL.
- D. Fox, "Adapting the sample size in particle filters through KLD-sampling", *IJRR*, 2003.
- P. Felzenszwalb, D. Huttenlocher, "Distance Transforms of Sampled Functions", *Theory of Computing*, 2012.
- R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm", CMU-RI-TR-92-01, 1992.
- S. Macenski et al., "Regulated Pure Pursuit for Robot Path Tracking", *Autonomous Robots*, 2023.
