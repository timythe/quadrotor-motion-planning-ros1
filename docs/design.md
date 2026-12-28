# Planner design

## Observability and guidance

A simulated 10 Hz sensor casts rays out to 5 m in a static voxel map. Each ray reports misses up to the first hit. The planner accumulates a separate map of unknown, free and occupied voxels. The independent test observer retains the full map for scoring.

The global search uses 26 neighbors and penalizes unknown cells and cells close to obstacles. Local target selection walks at most 3.6 m along the known prefix of that guide. A cell is locally usable only if the full one-voxel padding around it has been observed as free. The 3.6 m bound applies to target selection, not the total arclength of every dynamically feasible maneuver.

## Two ways to form a corridor

The geometric branch grows observed, axis-aligned boxes along the local path. The kinodynamic branch distinguishes nodes with different velocity bins at the same voxel. It integrates position and velocity in continuous coordinates and quantizes only the lookup key.

For a constant acceleration $u$ held for $h$ seconds,

$$
p^+=p+hv+\tfrac12 h^2u,\qquad v^+=v+hu.
$$

A node has 53 candidate actions, comprising coasting and two magnitudes in 26 directions. The default step is 0.45 s and the velocity bin width is 0.4 m/s. Each primitive costs $h(\rho+\lVert u\rVert^2)$ with $\rho=4$. Its speed is checked at both endpoints because the norm of affine velocity is convex. Recursive Bernstein subdivision checks that a curve stays inside observed free volume. An inconclusive check rejects the candidate.

For displacement $d$ from a node to a target at rest, the free-space heuristic minimizes the following fixed-time cost above the distance and braking-time lower bounds.

$$
J(T)=\rho T+\frac{12\lVert d\rVert^2}{T^3}
-\frac{12d^\top v}{T^2}+\frac{4\lVert v\rVert^2}{T}.
$$

Within 2.4 m, the planner attempts a cubic connection to zero terminal velocity. It validates the whole connection before acceptance. The first feasible connection, state binning and finite expansion budget rule out a claim of global optimality. Up to three nearby targets share a budget of 600 expansions per planning attempt. No hidden switch to the geometric planner occurs.

## From primitives to commands

The search result supplies a sequence of corridor boxes and knots. The optimizer fits piecewise seventh-degree Bernstein curves with fixed knot positions and shared internal derivatives. It penalizes integrated squared snap. Position control points must lie inside the corresponding box. Supporting planes approximate velocity and acceleration norm bounds during the solve. The final derivative bounds and curve visibility are checked again. Limits are 3 m/s and 2 m/s².

A 50 Hz supervisor requests a new trajectory approximately every 0.48 s. On a moving splice it preserves a short prefix of the previous plan, then matches position, velocity and acceleration. The default lead is 0.13 s. A plan taking more than 88% of that lead is rejected. This wall-clock deadline can change outcomes on a heavily loaded machine.

| Event | Response |
| --- | --- |
| New plan accepted | Track it, retaining its zero-velocity and zero-acceleration end |
| Fresh plan fails or the sensor becomes stale | Follow the previously checked stop suffix while it remains valid |
| Newly observed obstacle blocks the committed suffix | Validate a separate immediate braking maneuver |
| No valid braking maneuver | Abort the reference and report FAULT |
| Goal in an inflated obstacle | Stop and hold instead of declaring arrival |

The stop suffix is a contingency within a checked reference. A tracking error, delay, moving obstacle, missing visibility or unavailable thrust can invalidate physical safety assumptions.
