# Monte Carlo Localization (particle filter)

Code: [`particle_filter.hpp`](../src/autonav_core/include/autonav_core/particle_filter.hpp), [`particle_filter.cpp`](../src/autonav_core/src/particle_filter.cpp) ·
Tests: [`test_particle_filter.cpp`](../src/autonav_core/test/test_particle_filter.cpp) · Benchmark: [`pf_benchmark.cpp`](../src/autonav_core/benchmarks/pf_benchmark.cpp)

The posterior over the robot pose in a known map is represented by weighted samples (particles). Unlike the EKF, it
handles **multi-modal** beliefs: "I am in corridor A *or* corridor B". That is what makes global localization and
kidnapped-robot recovery possible.

## One filter cycle

```
predict(odom_prev, odom_curr)   move every particle with a noisy copy of the odometry increment
update(scan)                     w_i ← w_i · p(z | x_i)
estimate()                       weighted mean   (read here, before resampling)
resampleIfNeeded()               only if N_eff < 0.5·N
```

## Motion model: sampled odometry model (Probabilistic Robotics, Table 5.6)

The odometry increment is split into **rotate (δrot1) → translate (δtrans) → rotate (δrot2)**. Each part gets
Gaussian noise whose variance grows with the motion:

```
σ²(rot1)  = α1·δrot1² + α2·δtrans²
σ²(trans) = α3·δtrans² + α4·(δrot1² + δrot2²)
σ²(rot2)  = α1·δrot2² + α2·δtrans²
```

Two details:
- For tiny translations, `atan2` of a near-zero vector is meaningless, so all rotation goes into δrot2.
- **Reversing.** Driving straight backwards gives δrot1 ≈ π. Feeding π into the noise formula would inject ±π of heading
  noise. Rotation noise is therefore measured relative to the nearer of forward and backward
  (`ReversingDoesNotInjectHalfTurnOfNoise`). AMCL does the same.

## Sensor model: likelihood field (Table 6.3)

For each beam endpoint projected into the map, look up the distance `d` to the nearest obstacle:

```
p(beam) = z_hit · exp(−d² / 2σ²) + z_rand / z_max
```

- **Distance field precomputed once**, using the exact Euclidean distance transform of Felzenszwalb & Huttenlocher:
  O(cells), two separable 1D passes. Verified against brute force (`MatchesBruteForceOnRandomMap`).
- **Log space.** The product of 60 beam likelihoods underflows `double`. We sum log-likelihoods and subtract the max
  before exponentiating.
- **Max-range readings are skipped.** "No return" doesn't say where an obstacle is.
- **Beam subsampling** (`max_beams` = 60 of 360) controls cost; the update is O(N · beams).

## Resampling

- **Only when needed.** N_eff = 1 / Σwᵢ². Resampling when nothing was learned only throws away diversity.
- **Low-variance (systematic) resampling** for a fixed particle count: one random number, N evenly spaced pointers.
- **KLD-sampling** (Fox 2003; the "A" in AMCL) for an adaptive count. Particles are drawn one at a time into a histogram
  (0.5 m × 0.5 m × 10°) until N reaches the bound for the `k` occupied bins:

  ```
  N = (k−1)/(2ε) · [1 − 2/(9(k−1)) + √(2/(9(k−1))) · z]³      ε = 0.05, z = 2.326 (99 %)
  ```

  Global localization starts with 8000 particles; once converged the filter runs on ~500. Benchmark: **1.1 ms per update
  vs 16 ms** for a fixed 8000 particles, with the same accuracy.

## Recovery: augmented MCL (Table 8.3)

Two running averages of the measurement likelihood are kept: `w_slow` (α = 0.001) and `w_fast` (α = 0.1). If recent scans
fit much worse than usual (`w_fast ≪ w_slow`), the robot may have been moved, so a fraction `max(0, 1 − w_fast/w_slow)`
of the resampled particles is replaced with random poses in free space.

- The tracked quantity is the **per-beam geometric-mean likelihood**, `exp(log p(z|x) / beams)`, which stays in a
  sensible range whatever the beam count. The raw product underflows.
- **Deviation from AMCL:** AMCL resets both averages after injecting. Then the *bad* likelihood becomes the new
  baseline and injection stops before the filter has recovered. We don't reset. Kidnapped-robot benchmark: 20/20.

## Results (`pf_benchmark`, 20 seeds per scenario, default parameters)

| Scenario | Success | Median error | Final N | Time per update |
|---|---|---|---|---|
| Pose tracking (rough initial guess) | 20/20 | 1.0 cm | 300 | 0.6 ms |
| Global localization (uniform prior) | 16/20 | 1.7 cm | 500 | 1.1 ms |
| Kidnapped robot (teleported mid-run) | 20/20 | 1.0 cm | 500 | 6.6 ms |

Simulated 360-beam LiDAR, σ = 2 cm range noise, wheel odometry with 3 % per-step error, 12 m × 8 m map.

### Failure analysis: global localization

Every global-localization failure ends **exactly 6.05 m away with a 180° heading error**: the pose rotated by 180° about
the centre of the room. The test map is nearly symmetric under that rotation; only one partial wall breaks the symmetry.
If no particle starts in the basin of the true pose, the mirrored hypothesis wins and nothing distinguishes them later.

What was tried, each with 50 seeds so noise doesn't drive the conclusion:

| Change | Global success |
|---|---|
| Likelihood exponent 1.0 / 0.3 / 0.1 (tempering the over-confident beam product) | 36/50 / 35/50 / 36/50 |
| Fixed 8000 particles instead of adaptive (20 seeds) | 15/20, same failures |

Neither helps, so the limit is the **ambiguity of the environment, not the filter's parameters**. An early 10-seed sweep
suggested the exponent helped. The 50-seed run showed that was noise, so the default stayed at the plain Bayes update
(`likelihood_exponent = 1.0`). In practice (Nav2/AMCL), the operator gives an initial pose in RViz; global localization is
a fallback. Ideas for later: sensor-resetting localization (sample particles from the scan itself), or a
geometric place-recognition prior.

## Known limitations

- `estimate()` is the weighted mean: correct for a unimodal belief, meaningless between two modes. AMCL clusters the
  particles (k-d tree) and reports the heaviest cluster.
- The likelihood field ignores "negative information" (a beam passing *through* where the map has a wall). The full beam
  model uses it, but costs a ray cast per beam.

## Questions to be ready for

- *Why a particle filter for localization but an EKF for odometry?* The global pose belief can be multi-modal
  (symmetric corridors, kidnapping); an EKF can only represent one Gaussian. Odometry fusion is unimodal and needs
  to be smooth and fast.
- *What is particle deprivation?* No particles near the true state. Causes: too few particles, over-confident
  likelihoods, resampling too often. Fixes: more or adaptive particles, resample only when N_eff is low, random injection.
- *Why low-variance resampling?* O(N), lower variance than independent draws, and resampling an already-uniform
  set returns it unchanged.
