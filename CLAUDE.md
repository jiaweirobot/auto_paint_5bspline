# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Two ROS 2 (Humble) `ament_cmake` C++17 packages that generate a cubic B-spline path between a start and goal `Pose2d` (x, y, yaw). Both compress the curve into **6 geometric parameters** `x = [ds, de, dt2, dn2, dt3, dn3]` instead of optimizing raw control points, and both keep start/goal position and heading as hard constraints via clamped B-spline endpoints. They solve the same problem with different backends:

- `six_param_bspline_osqp_generator` — solves for the 6 params with **OSQP** (QP), handling the nonlinear max-curvature constraint by sequential linearization. Depends on `solver_vendor` for OSQP/QDLDL.
- `control_point_gennerator` — no solver dependency. Uses a **Cubic Hermite** initial guess to fix `P1/P4`, then **grid-searches** `dt2/dn2/dt3/dn3`, filters candidates against geometric/curvature constraints, and picks the best by a normalized length + smoothness cost.

The `control_point/` directory holds only reference output PNGs, not source.

Note: the READMEs assume these packages live in the `src/` of a larger ROS 2 workspace (paths like `/home/zg/pathplan/path_planner`). This repo is that `src/` content.

## Control point parameterization (shared by both packages)

```
P0 = S                         P3 = E - dt3*Tc + dn3*Nc
P1 = S + ds*Ts                 P4 = E - de*Te
P2 = S + dt2*Tc + dn2*Nc       P5 = E
```
`Ts/Te` = start/goal heading unit vectors; `Tc = (E-S)/|E-S|`; `Nc = (-Tc.y, Tc.x)`.

## Build

Requires a ROS 2 Humble environment (`source /opt/ros/humble/setup.bash`) and `colcon`. Build from the enclosing workspace root, not from a package dir:

```bash
colcon build --packages-up-to control_point_gennerator
colcon build --packages-up-to six_param_bspline_osqp_generator
source install/setup.bash
```

Both packages compile with `-Wall -Wextra -Wpedantic`. Each vendors its own copy of `bspline_curve.hpp/.cpp` so packages stay independent — a change to B-spline math must be made in both trees to stay in sync.

## Run

```bash
# OSQP demo -> /tmp/six_param_bspline_osqp_generator/demo.csv
ros2 launch six_param_bspline_osqp_generator six_param_bspline_osqp_generator_demo.launch.py

# Grid-search test -> /tmp/control_point_gennerator/latest.csv
ros2 launch control_point_gennerator control_point_gennerator_test.launch.py
```
Node parameters come from each package's `params/*.yaml` (loaded via the launch file).

## Loop testing and plotting

```bash
# Batch cases; also saves failure PNG + .log for infeasible poses
ros2 run six_param_bspline_osqp_generator run_six_param_bspline_loop_test.py \
  --output-dir /tmp/six_param_bspline_osqp_generator/loop_snapshots --case-count 10 --max-curvature 0.5

# Plot a result CSV (omit --output for an interactive window)
ros2 run six_param_bspline_osqp_generator plot_six_param_bspline_result.py <csv> --max-curvature 0.5 --output <png>
ros2 run control_point_gennerator plot_control_point_gennerator_result.py <csv> --output <png>
```
CSV columns: start/goal, the 6 variables, final control points, and per-sample `x/y/yaw/yaw_deg/curvature/arc_length`.

## B-spline backend config (both packages)

Configured under `cubic_bspline_osqp:` / `cubic_bspline_progressive:` in the YAML:
- `param_mode`: 0=uniform, 1=centripetal, 2=chord-length.
- `basis_mode`: 0=uniform open, 1=uniform clamped, 2=non-uniform clamped, 3=quasi-uniform.
- `control_point_method`: 0=use the 6 points directly, 1=interpolation, 2=approximation.

To strictly preserve start/goal position and heading, use `basis_mode` 1/2/3 with `control_point_method=0`. In `control_point_gennerator`, the endpoint-heading hard constraint (`enforce_direct_control_points_for_heading=true`) requires `control_point_method=0`.

## Key behavioral notes

- **OSQP package**: the 6 variables have independent box bounds only — no `dt2+dt3` ordering constraint, so `P2/P3` need not stay ordered along the chord. Max curvature is enforced by re-solving with first-order curvature linearizations; if the final resampled curve still exceeds `max_curvature`, `generate()` fails and sets `result.error_message`.
- **Grid-search package**: `ds/de` are fixed from the Hermite projection and are NOT searched; only `dt2/dn2/dt3/dn3` are enumerated (`count`^4, default 9^4 = 6561 before filtering). Candidates pass through chord-progression, midpoint-split, ordering, endpoint-heading, and strict max-curvature filters, then are ranked by `J = weight_length*L_norm + weight_smooth*S_norm`.

See each package's `README.md` (Chinese) for the full constraint/cost derivations.
