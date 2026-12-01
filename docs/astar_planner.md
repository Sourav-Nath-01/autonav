# Cost-aware A* global planner

Code: [`astar_planner.hpp`](../src/autonav_core/include/autonav_core/astar_planner.hpp), [`astar_planner.cpp`](../src/autonav_core/src/astar_planner.cpp) · Tests: [`test_astar_planner.cpp`](../src/autonav_core/test/test_astar_planner.cpp)

## Search space

- 8-connected grid on the Nav2 costmap: 0 = free, 1–252 = inflated (closer to obstacles = higher), 253 = inscribed
  (the robot's footprint would touch an obstacle), 254 = lethal, 255 = unknown.
- Cells with cost ≥ `obstacle_cost` (default 253) are blocked. Unknown space is blocked unless `allow_unknown`.
- **No corner cutting.** A diagonal move needs both side cells free; otherwise the robot would clip the corner (`DoesNotCutCorners`).

## Cost function

```
step cost = step length · (1 + cost_weight · cell_cost / 252)       step length ∈ {1, √2}
```

`cost_weight = 0` gives the geometrically shortest path. Larger values trade path length for clearance from obstacles
(`CostWeightTradesLengthForClearance`: with weight 0 the path drives through a high-cost band; with weight 3 it detours).

## Heuristic: octile distance

```
h = (dx + dy) + (√2 − 2) · min(dx, dy)
```

This is the exact path length on an empty 8-connected grid. Every step costs at least its length (cost factor ≥ 1), so it is
**admissible** (never overestimates) and **consistent**. A* therefore returns the optimal path and never needs to re-open a
closed node.

Proof by test, not by argument: `MatchesDijkstraOnRandomCostmaps` compares A*'s cost against a reference Dijkstra on 20
random 40×30 costmaps with 20 % obstacles. They agree to 1e-6.

## Implementation notes

- Open list: binary heap (`std::priority_queue`) with **lazy deletion**. Improving a node pushes a duplicate; stale
  entries are skipped when popped because the node is already closed. This is simpler than a decrease-key heap and usually faster.
- **Tie-breaking** prefers larger g among equal f. On open grids many nodes share the same f; preferring the deeper one
  heads straight for the goal and expands far fewer nodes.
- Each failure has its own status (`start in collision`, `goal outside map`, `no path`, `expansion limit`). They map one-to-one
  onto Nav2's planner exceptions, so behaviour trees can react differently to each.

## Path smoothing

The raw 8-connected path zig-zags. Gradient descent on

```
Σ w_data · |yᵢ − xᵢ|² + w_smooth · |yᵢ₋₁ − 2yᵢ + yᵢ₊₁|²
```

pulls each point towards its original position and towards the midpoint of its neighbours. End points stay fixed, and
any step that would move a point into a blocked cell is rejected (`KeepsEndpointsAndStaysCollisionFree`).

## Questions to be ready for

- *A\* vs Dijkstra?* Dijkstra is A\* with h = 0: also optimal, but it expands in every direction.
- *Weighted A\* (f = g + ε·h, ε > 1)?* Faster and at most ε times the optimal cost. Useful under a tight planning-time budget.
- *Grid A\* vs RRT\*?* Grids suit 2D/3D with a costmap and give deterministic, optimal results. Sampling planners
  scale to high-dimensional spaces (arms, legged footstep planning) where grids explode.
- *Why does a car-like or legged robot need more?* Grid A\* ignores heading and turning radius. Hybrid A\* searches over
  (x, y, θ) with motion primitives and returns kinematically feasible paths (Nav2's Smac planner).
