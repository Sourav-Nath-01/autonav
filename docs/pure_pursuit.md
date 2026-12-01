# Pure Pursuit path tracking

Code: [`pure_pursuit.hpp`](../src/autonav_core/include/autonav_core/pure_pursuit.hpp), [`pure_pursuit.cpp`](../src/autonav_core/src/pure_pursuit.cpp) · Tests: [`test_pure_pursuit.cpp`](../src/autonav_core/test/test_pure_pursuit.cpp)

## Core geometry

Work in the robot frame: robot at the origin, facing +x. Pick the point on the path at distance L ahead (the *lookahead
point*, (x, y)). There is exactly one circular arc that starts at the origin tangent to the heading and passes through it.
Its curvature is:

```
κ = 2y / (x² + y²) = 2y / L²          ω = v · κ
```

Derivation: the circle's centre is at (0, R). Then x² + (y − R)² = R², which gives x² + y² = 2yR, so κ = 1/R = 2y/L².

The lookahead point is found by intersecting the lookahead circle with the first path segment that leaves it,
solving `|a + t(b − a)|² = L²` for t ∈ [0, 1]. That makes it continuous along the path rather than jumping between waypoints.

## Speed regulation (from the "Regulated Pure Pursuit" ideas used in Nav2)

| Feature | Rule | Why |
|---|---|---|
| Adaptive lookahead | L = clamp(v · t_lookahead, L_min, L_max) | Short L at low speed is accurate; long L at high speed is stable |
| Curvature slowdown | v ← v · R / R_min if R < R_min | Tight turns at full speed overshoot |
| Approach slowdown | v ∝ remaining path length near the goal | Stop at the goal without overshooting it |
| Rotate in place | if \|atan2(y, x)\| > 45° → v = 0, ω = ±ω_rot | A differential drive can turn on the spot; driving a huge arc to reach a point behind it is worse |
| ω saturation | if \|ω\| > ω_max: ω = ±ω_max, v = ω_max / \|κ\| | Clipping ω alone would leave the arc; lowering v keeps the robot on it |

## Lookahead trade-off

- **L too small:** the robot reacts to every tiny path deviation and oscillates.
- **L too large:** smooth, but cuts corners, which can be dangerous near obstacles.

## Evidence

`ClosedLoopTracksSCurve` runs the controller in closed loop on a simulated unicycle following an S-curve (0.8 m amplitude,
6 m long), with path pruning as in the Nav2 plugin. It must reach the goal within 5 cm with < 10 cm maximum cross-track error.

## Questions to be ready for

- *Pure Pursuit vs Stanley vs MPC?* Pure Pursuit is geometric and has one main tuning knob (L); it ignores dynamics.
  Stanley uses heading and cross-track error at the front axle, a good fit for car-like robots. MPC optimises a
  trajectory over a horizon under velocity and acceleration constraints: best behaviour, much more computation
  (Nav2's MPPI controller).
- *Why does Pure Pursuit cut corners?* It aims at a point L ahead, so it starts turning before the corner. Shorter L or
  curvature-based slowdown reduces this.
- *Is it stable?* For a path of constant curvature and reasonable L the tracking error converges. Instability shows up as
  oscillation when L is too small relative to speed and control latency.
