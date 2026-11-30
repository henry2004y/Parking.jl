# API Reference

This page documents the public API of `Parking`. All symbols listed here
are exported from the package.

## Vehicle and geometry

```@docs
Vehicle
Pose
Rectangle
vehicle_length
min_turning_radius
outer_turning_radius
compact_car
sedan
suv
pickup_truck
corners
footprint
rear_axle_pose
center_pose
```

## Environment, spots, and scenarios

```@docs
ParkingSpot
spot_corners
Environment
inflate_rect
with_clearance
build_lot
parallel_parking
perpendicular_parking
perpendicular_nose_out
three_rows_parking
angled_parking
garage_parking
garage_exit_region
garage_exit_heuristic
```

## Collision checking and clearance

```@docs
is_collision
collision_reason
path_clear
segment_clear
ClearanceInfo
clearance_details
min_clearance
```

## Planning and kinematic reversal

```@docs
Control
PlanResult
step_vehicle
plan_park
plan_leave
plan_park_via_leave
reverse_path
reverse_controls
reverse_maneuver
```

The planner reports its outcome through `PlanResult`. The `status` field is one of
the `PlanStatus` values: `SUCCESS`, `NO_PATH_FOUND`, `START_IN_COLLISION`, or
`GOAL_IN_COLLISION`. The `reason` field carries a human readable description of
the outcome, e.g. `"start pose is in collision (not in a valid free space)"`.

## Simulation and refinement

```@docs
simulate
refine_path
Trajectory
duration
trajectory
```

## Quantitative analysis

```@docs
ClearanceProfile
clearance_profile
SweptFootprint
swept_footprint
ManeuverMetrics
analyze_maneuver
RobustnessResult
robustness_analysis
StrategyOption
StrategyComparison
compare_parking_strategies
FeasibilityMap
feasibility_map
GeometrySweep
geometry_sweep
```

## Visualization

Drawing and animation are provided by optional package extensions, so the core
package stays lightweight:

- `ParkingPlots` - loaded automatically when `Plots` is in scope.
  Provides `plot_scene`, `plot_pose!`, `plot_path!`, `plot_swept_area!`,
  `plot_robustness!`, `plot_clearance_profile`, `plot_comparison`,
  `plot_feasibility_map`, and `animate_parking`.
- `ParkingMakie` - loaded automatically when `WGLMakie` is in scope (which pulls
  in `Makie` and `Bonito`). Provides `plot_scene!`, `makie_scene`, the
  interactive `designer`, plus all backend-agnostic analysis plots.

`plot_pose!`, `plot_path!`, `plot_swept_area!`, and `plot_robustness!` are
backend-agnostic: their `target` is a `Plots.Plot` (Plots backend) or a Makie
`Axis` (Makie backend). Load the matching backend before calling any of these,
e.g. `using Parking, Plots` or `using Parking, WGLMakie`.

```@docs
plot_scene
plot_scene!
plot_pose!
plot_path!
plot_swept_area!
plot_robustness!
plot_clearance_profile
plot_comparison
plot_feasibility_map
makie_scene
animate_parking
designer
```
