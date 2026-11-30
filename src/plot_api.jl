# Plotting API (backend-agnostic)
#
# This file declares the names of the plotting / visualization functions used by
# Parking. The actual implementations live in optional package extensions that
# are only loaded when the corresponding backend is available:
#
#   * ParkingPlots  (requires Plots.jl)
#       plot_scene, plot_pose!, plot_path!, plot_swept_area!,
#       plot_clearance_profile, plot_comparison, plot_feasibility_map,
#       plot_robustness!, animate_parking
#   * ParkingMakie  (requires WGLMakie.jl, which pulls in Makie and Bonito)
#       plot_scene!, plot_pose!, plot_path!, plot_swept_area!,
#       plot_clearance_profile, plot_comparison, plot_feasibility_map,
#       plot_robustness!, makie_scene, designer
#
# Calling any of these without the relevant backend loaded raises a MethodError,
# which is the intended signal that you need to `using Plots` (or
# `using WGLMakie`) first.

"""
    plot_scene(env, vehicle; kwargs...)

Render the static parking scene with Plots.jl. Provided by the
`ParkingPlots` extension (load `Plots` first).
"""
function plot_scene end

"""
    plot_pose!(target, vehicle, pose; kwargs...)

Draw a vehicle footprint at `pose` into `target`, which is a `Plots.Plot` (Plots
backend) or a Makie `Axis` (Makie backend).
"""
function plot_pose! end

"""
    plot_path!(target, path; vehicle=nothing, kwargs...)

Draw a planned `path` (a vector of `Pose` or a `PlanResult`) into `target`.
"""
function plot_path! end

"""
    plot_swept_area!(target, vehicle, path_or_res; kwargs...)

Overlay the vehicle's swept body envelope (translucent footprints and front/rear
bumper corner tracks) onto `target`, highlighting front overhang swing and rear
inner-wheel cut-in.
"""
function plot_swept_area! end

"""
    plot_clearance_profile(vehicle, env, target; kwargs...)
    plot_clearance_profile(cmp::StrategyComparison; kwargs...)

Plot the exact minimum clearance (in meters) along a maneuver (highlighting the
tightest pinch point) or compare clearance profiles across all options in a
[`StrategyComparison`](@ref).
"""
function plot_clearance_profile end

"""
    plot_comparison(cmp::StrategyComparison; kwargs...)

Render a multi-panel visual comparison of all parking and leaving strategies in
`cmp`, showing each maneuver's trajectory, swept corridor, pinch point, and key
metrics (gear shifts, length, minimum clearance, robustness).
"""
function plot_comparison end

"""
    plot_feasibility_map(fmap::FeasibilityMap; env=nothing, metric=:gear_changes, kwargs...)

Visualize a 2D [`FeasibilityMap`](@ref) as a heatmap (of `:gear_changes`,
`:path_length`, `:min_clearance`, or `:feasible`), optionally overlaid with the
garage / lot obstacles.
"""
function plot_feasibility_map end

"""
    plot_robustness!(target, rob::RobustnessResult; kwargs...)

Overlay the Monte Carlo perturbation funnel from [`robustness_analysis`](@ref)
onto `target`, drawing collision-free rollouts in green and colliding rollouts
in red.
"""
function plot_robustness! end

"""
    animate_parking(env, vehicle, path; kwargs...)

Animate the vehicle along `path` and export a GIF. Provided by the
`ParkingPlots` extension.
"""
function animate_parking end

"""
    plot_scene!(ax, env, vehicle; kwargs...)

Render the static parking scene into an existing Makie `Axis`. Provided by the
`ParkingMakie` extension.
"""
function plot_scene! end

"""
    makie_scene(env, vehicle; kwargs...) -> Makie.Figure

Create a new `Makie.Figure` showing the static scene. Provided by the
`ParkingMakie` extension.
"""
function makie_scene end

"""
    designer(; vehicle=sedan(), bounds=Rectangle(0.0, 0.0, 24.0, 12.0, 0.0)) -> Bonito.App

Launch the interactive Bonito + Makie parking-scenario designer (a web canvas).
Provided by the `ParkingMakie` extension.
"""
function designer end

export plot_scene, plot_pose!, plot_path!, plot_swept_area!,
    plot_clearance_profile, plot_comparison, plot_feasibility_map,
    plot_robustness!, animate_parking,
    plot_scene!, makie_scene, designer
