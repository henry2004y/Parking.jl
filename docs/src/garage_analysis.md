# Garage Parking vs. Leaving Analysis

Anyone who parks in a tight home garage quickly notices a paradox: **getting the
car *out* of the garage feels effortless, while parking it *in* can take careful
alignment and multiple K-turns.**

Yet under the bicycle kinematic model, motion is **mathematically time-reversible**:
if controls `(v, δ, dt)` carry your car cleanly out of the garage onto the
street, then replaying `(-v, δ, dt)` in reverse order is guaranteed to carry your
car from the street right back into the garage without touching a wall.

`Parking.jl` provides a realistic garage scenario and analysis toolkit to study
**why** this asymmetry exists in practice and to compare your real-world options
visually.

## Why leaving is easier than parking

Four distinct effects show up directly in the simulator:

1. **Error amplification (funnel vs. needle)**:
   When you *leave* a garage, you start already centered and aligned inside the
   narrow doorway. Small steering or alignment errors (`Δx, Δy, Δθ, Δδ`) only
   accumulate *after* you have cleared the door jambs, where they fan out
   harmlessly into the wide driveway or alley. When you *enter* along the exact
   time-reversed path, the same errors accumulate *before* reaching the doorway
   and frequently clip a jamb.
2. **Target-set asymmetry**:
   Parking requires hitting a narrow target box (tight lateral and heading
   tolerances). Leaving only requires reaching *any* clear pose in the open
   driveway/street ([`garage_exit_region`](@ref)).
3. **Front-wheel steering asymmetry (nose-in vs. back-in)**:
   Because the front wheels steer while the rear axle acts as the pivot,
   **backing in** places the pivoting rear axle through the narrow doorway first
   while the front overhang swings freely in the open aisle. That typically
   requires fewer gear shifts, less aisle width, and yields an effortless
   nose-out exit.
4. **Search asymmetry (the "reverse-the-exit" trick)**:
   Even for a path planner, expanding *out* of a narrow doorway into open space
   avoids the dead-ends that trap forward search entering a tight opening.
   [`plan_park_via_leave`](@ref) solves the easier exit problem first and
   time-reverses the controls via [`reverse_maneuver`](@ref), often expanding
   3–5× fewer search nodes.

## Running a garage study

```julia
using Parking

vehicle = sedan()                       # also: compact_car(), suv(), pickup_truck()
env, _ = garage_parking(;
    garage_width = 3.2,
    garage_depth = 6.0,
    door_width   = 2.55,
    aisle_width  = 6.5,
    vehicle      = vehicle,
)

street_pose = Pose(-5.0, -3.2, 0.0)
exit_fn = garage_exit_region(vehicle)
exit_h  = garage_exit_heuristic(vehicle)

cmp = compare_parking_strategies(vehicle, env, street_pose;
    clearance      = 0.12,
    exit_region    = exit_fn,
    exit_heuristic = exit_h,
    n_trials       = 80,
)
println(cmp)
```

This compares all strategies side by side: gear shifts (K-turns), path length,
exact minimum clearance and pinch-point bumper corner, swept floor area, planner
search effort, and Monte Carlo survival rate under realistic driver alignment
and steering noise ([`robustness_analysis`](@ref)).

## Visualizing the options

Load either `Plots` or `WGLMakie` alongside `Parking` to visualize the options:

```julia
using Plots   # or: using WGLMakie

# Multi-panel comparison: path, gear-change cusps, swept corridor,
# perturbation funnel (green = safe, red = collision), and exact pinch point
plot_comparison(cmp; show_swept = true, show_robustness = true)

# Exact minimum obstacle clearance along each maneuver
plot_clearance_profile(cmp)

# "Where in the alley should I start my turn?"
fmap = feasibility_map(vehicle, env, -7.0:1.0:3.0, -5.0:0.75:-2.0;
                       θ = 0.0, orientation = :reverse, clearance = 0.12)
plot_feasibility_map(fmap; env = env, metric = :gear_changes)
```

## Sweeping garage or vehicle dimensions

Use [`geometry_sweep`](@ref) to test how door width, alley width, or vehicle
size (e.g. comparing `sedan()` vs. `suv()`) affects nose-in vs. back-in parking:

```julia
sw = geometry_sweep(
    dw -> garage_parking(; door_width = dw, vehicle = suv()),
    [2.4, 2.6, 2.8, 3.0],
    suv(), street_pose;
    param_name = "door_width",
    orientations = (:spot, :reverse),
    clearance = 0.10,
)
println(sw)
```

A full runnable script is included in `examples/garage_study.jl`.
