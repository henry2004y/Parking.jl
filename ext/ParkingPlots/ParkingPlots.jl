# ParkingPlots
#
# Plots.jl backend for Parking. This extension is loaded automatically
# when Plots.jl is imported alongside Parking. It implements the
# plotting functions declared in `src/plot_api.jl`.

module ParkingPlots

using Parking
using Plots
using Printf: @sprintf

import Parking: plot_scene, plot_pose!, plot_path!, plot_swept_area!,
    plot_clearance_profile, plot_comparison, plot_feasibility_map,
    plot_robustness!, animate_parking

"""
    plot_scene(env, vehicle; title="Parking Scene", show_spot=true, show_neighbors=true)

Draw the static scene: the lot bounds, obstacles, the target spot, and the
neighbor spots (for drawing only). Returns a `Plots.Plot`.
"""
function plot_scene(
        env::Environment, vehicle::Vehicle;
        title::String = "Parking Scene",
        show_spot::Bool = true,
        show_neighbors::Bool = true,
        size::Tuple{Int, Int} = (760, 500),
        legend = :topright
    )
    plt = plot(
        aspect_ratio = :equal, legend = legend,
        xlabel = "x (m)", ylabel = "y (m)", title = title,
        grid = true, size = size
    )

    _plot_rect!(
        plt, env.bounds; fillcolor = :white, linecolor = :black,
        lw = 2, label = "Drivable area", fillalpha = 0.0
    )

    for o in env.obstacles
        _plot_rect!(
            plt, o; fillcolor = :gray, linecolor = :black,
            lw = 1, label = "", fillalpha = 0.5
        )
    end

    if show_neighbors
        for ns in env.neighbor_spots
            cs = spot_corners(ns)
            _plot_poly!(
                plt, cs; fillcolor = :lightgray, linecolor = :gray,
                lw = 1, label = "", fillalpha = 0.35
            )
        end
    end

    if show_spot
        cs = spot_corners(env.spot)
        _plot_poly!(
            plt, cs; fillcolor = :lightgreen, linecolor = :green,
            lw = 1.5, label = "Target spot", fillalpha = 0.25
        )
    end

    return plt
end

"""
    plot_pose!(plt, vehicle, pose; color=:red, label="", show_heading=true)

Draw the vehicle footprint at a given pose into an existing plot, with a front
bumper / heading indicator so nose-in vs. back-in orientation is immediately clear.
"""
function plot_pose!(
        plt::Plots.Plot, vehicle::Vehicle, pose::Pose;
        color = :red, label::String = "", fillalpha::Float64 = 0.38,
        show_heading::Bool = true
    )
    fp = footprint(vehicle, pose)
    _plot_poly!(
        plt, fp; fillcolor = color, linecolor = color, lw = 1.3,
        label = label, fillalpha = fillalpha
    )
    if show_heading
        # Highlight front bumper edge (corners 1 and 2) and heading arrow from rear axle
        plot!(
            plt, [fp[1][1], fp[2][1]], [fp[1][2], fp[2][2]];
            color = color, lw = 2.6, label = ""
        )
        front_mid_x = 0.5 * (fp[1][1] + fp[2][1])
        front_mid_y = 0.5 * (fp[1][2] + fp[2][2])
        plot!(
            plt, [pose.x, front_mid_x], [pose.y, front_mid_y];
            color = color, lw = 1.2, linestyle = :solid, label = ""
        )
    end
    return plt
end

"""
    plot_path!(plt, path; vehicle=nothing, color=:blue, lw=1.5, label="Planned path")
    plot_path!(plt, res::PlanResult; vehicle=nothing, color_by_gear=true, kwargs...)

Draw a planned path (rear-axle polyline and start/goal vehicle footprints) into
`plt`. When given a [`PlanResult`](@ref) with `color_by_gear=true`, forward
segments are drawn in blue, reverse segments in purple, and gear-change cusps
are highlighted with diamond markers.
"""
function plot_path!(
        plt::Plots.Plot, path::Vector{Pose}; vehicle = nothing,
        color = :blue, lw::Float64 = 1.6, label::String = "Planned path"
    )
    if !isempty(path)
        xs = [p.x for p in path]
        ys = [p.y for p in path]
        plot!(
            plt, xs, ys; color = color, lw = lw, label = label,
            linestyle = :dash
        )
    end
    if vehicle !== nothing && !isempty(path)
        plot_pose!(plt, vehicle, path[1]; color = :green, label = "Start")
        plot_pose!(plt, vehicle, path[end]; color = :red, label = "Goal")
    end
    return plt
end

function plot_path!(
        plt::Plots.Plot, res::PlanResult; vehicle = nothing,
        color = :blue, reverse_color = :purple,
        lw::Float64 = 1.8, color_by_gear::Bool = true,
        label::String = "Planned path"
    )
    isempty(res.path) && return plt
    if !color_by_gear || length(res.controls) != length(res.path) - 1
        return plot_path!(
            plt, res.path; vehicle = vehicle, color = color,
            lw = lw, label = label
        )
    end
    fwd_labeled = false
    rev_labeled = false
    cusp_x = Float64[]
    cusp_y = Float64[]
    prev_dir = 0
    for (i, c) in enumerate(res.controls)
        dir = c.v >= 0.0 ? 1 : -1
        p1, p2 = res.path[i], res.path[i + 1]
        if dir > 0
            lbl = fwd_labeled ? "" : "Forward"
            fwd_labeled = true
            plot!(
                plt, [p1.x, p2.x], [p1.y, p2.y];
                color = color, lw = lw, linestyle = :solid, label = lbl
            )
        else
            lbl = rev_labeled ? "" : "Reverse"
            rev_labeled = true
            plot!(
                plt, [p1.x, p2.x], [p1.y, p2.y];
                color = reverse_color, lw = lw, linestyle = :dash, label = lbl
            )
        end
        if prev_dir != 0 && dir != prev_dir
            push!(cusp_x, p1.x)
            push!(cusp_y, p1.y)
        end
        prev_dir = dir
    end
    if !isempty(cusp_x)
        scatter!(
            plt, cusp_x, cusp_y; marker = :diamond, markersize = 5,
            color = :orange, markerstrokecolor = :black, label = "Gear switch"
        )
    end
    if vehicle !== nothing
        plot_pose!(plt, vehicle, res.path[1]; color = :green, label = "Start")
        plot_pose!(plt, vehicle, res.path[end]; color = :red, label = "Goal")
    end
    return plt
end

"""
    plot_swept_area!(plt, vehicle, target; n_sub=3, color=:steelblue, show_corners=true)

Overlay the vehicle's swept body envelope and front/rear bumper corner tracks
onto `plt` to visualize front-overhang swing and rear inner-wheel cut-in.
"""
function plot_swept_area!(
        plt::Plots.Plot, vehicle::Vehicle,
        target::Union{PlanResult, Vector{Pose}};
        n_sub::Int = 3, color = :steelblue,
        fillalpha::Float64 = 0.07,
        show_corners::Bool = true
    )
    sf = swept_footprint(vehicle, target; n_sub = n_sub)
    isempty(sf.footprints) && return plt
    for fp in sf.footprints
        _plot_poly!(
            plt, fp; fillcolor = color, linecolor = color,
            lw = 0.25, label = "", fillalpha = fillalpha
        )
    end
    if show_corners
        plot!(
            plt, first.(sf.front_left), last.(sf.front_left);
            color = :darkorange, lw = 1.0, linestyle = :dot, label = "Front corners"
        )
        plot!(
            plt, first.(sf.front_right), last.(sf.front_right);
            color = :darkorange, lw = 1.0, linestyle = :dot, label = ""
        )
        plot!(
            plt, first.(sf.rear_left), last.(sf.rear_left);
            color = :teal, lw = 0.9, linestyle = :dot, label = "Rear corners"
        )
        plot!(
            plt, first.(sf.rear_right), last.(sf.rear_right);
            color = :teal, lw = 0.9, linestyle = :dot, label = ""
        )
    end
    return plt
end

"""
    plot_robustness!(plt, rob::RobustnessResult; alpha=0.45)

Overlay perturbed Monte Carlo trajectories from `rob` onto `plt` (green = safe,
red = collided).
"""
function plot_robustness!(
        plt::Plots.Plot, rob::RobustnessResult;
        alpha::Float64 = 0.45, lw::Float64 = 1.0
    )
    safe_lbl = false
    fail_lbl = false
    for (traj, ok) in zip(rob.sample_trajectories, rob.sample_safe)
        isempty(traj) && continue
        xs = [p.x for p in traj]
        ys = [p.y for p in traj]
        if ok
            plot!(
                plt, xs, ys; color = :forestgreen, alpha = alpha, lw = lw,
                label = safe_lbl ? "" : "Safe rollout"
            )
            safe_lbl = true
        else
            plot!(
                plt, xs, ys; color = :crimson, alpha = alpha, lw = lw,
                label = fail_lbl ? "" : "Colliding rollout"
            )
            fail_lbl = true
        end
    end
    return plt
end

"""
    plot_clearance_profile(vehicle, env, target; n_sub=4, safety_line=0.15, title="Clearance Profile")
    plot_clearance_profile(cmp::StrategyComparison; n_sub=4, safety_line=0.15)

Plot exact minimum obstacle clearance (m) along the maneuver arc length.
"""
function plot_clearance_profile(
        vehicle::Vehicle, env::Environment,
        target::Union{PlanResult, Vector{Pose}};
        n_sub::Int = 4, safety_line::Float64 = 0.15,
        title::String = "Minimum Clearance Profile"
    )
    prof = clearance_profile(vehicle, env, target; n_sub = n_sub)
    plt = plot(
        xlabel = "Traveled distance (m)", ylabel = "Min clearance (m)",
        title = title, grid = true, legend = :topright, size = (720, 360)
    )
    isempty(prof.arc_length) && return plt

    plot!(
        plt, prof.arc_length, prof.distances; lw = 2.0, color = :royalblue,
        label = "Clearance"
    )
    if safety_line > 0
        hline!(
            plt, [safety_line]; color = :red, linestyle = :dash, lw = 1.2,
            label = @sprintf("Target margin (%.2f m)", safety_line)
        )
    end
    idx = prof.pinch_index
    if idx > 0
        info = prof.details[idx]
        scatter!(
            plt, [prof.arc_length[idx]], [prof.distances[idx]];
            color = :red, markersize = 6,
            label = @sprintf("Pinch: %.3f m (%s)", info.distance, info.corner)
        )
    end
    return plt
end

function plot_clearance_profile(
        cmp::StrategyComparison; n_sub::Int = 4,
        safety_line::Float64 = 0.15,
        title::String = "Clearance Profile Comparison"
    )
    plt = plot(
        xlabel = "Traveled distance (m)", ylabel = "Min clearance (m)",
        title = title, grid = true, legend = :outertopright, size = (860, 400)
    )
    for opt in cmp.options
        opt.metrics.success || continue
        prof = clearance_profile(cmp.vehicle, cmp.env, opt.result; n_sub = n_sub)
        isempty(prof.arc_length) && continue
        plot!(plt, prof.arc_length, prof.distances; lw = 1.8, label = opt.name)
    end
    if safety_line > 0
        hline!(
            plt, [safety_line]; color = :black, linestyle = :dash, lw = 1.2,
            label = @sprintf("Margin (%.2f m)", safety_line)
        )
    end
    return plt
end

"""
    plot_comparison(cmp::StrategyComparison; show_swept=true, show_robustness=true,
                    ncols=2, panel_size=(460, 360))

Render a multi-panel comparison of all strategies in `cmp`, showing each path,
swept corridor, optional perturbation funnel, pinch point, and maneuver metrics.
"""
function plot_comparison(
        cmp::StrategyComparison;
        show_swept::Bool = true,
        show_robustness::Bool = true,
        ncols::Int = 2,
        panel_size::Tuple{Int, Int} = (460, 360)
    )
    n = length(cmp.options)
    nrows = cld(n, ncols)
    panels = Vector{Plots.Plot}(undef, n)

    for (i, opt) in enumerate(cmp.options)
        m = opt.metrics
        ttl = if m.success
            rob_str = opt.robustness === nothing ? "" :
                @sprintf(" | safe %.0f%%", 100 * opt.robustness.survival_rate)
            @sprintf(
                "%s\n%dg | %.1fm | clr %.2fm%s",
                opt.name, m.gear_changes, m.total_length, m.min_clearance, rob_str
            )
        else
            "$(opt.name)\nFAILED ($(m.status))"
        end
        p = plot_scene(
            cmp.env, cmp.vehicle; title = ttl, legend = false,
            size = panel_size
        )
        if m.success
            if show_swept
                plot_swept_area!(
                    p, cmp.vehicle, opt.result; n_sub = 2,
                    show_corners = false, fillalpha = 0.06
                )
            end
            if show_robustness && opt.robustness !== nothing
                plot_robustness!(p, opt.robustness; alpha = 0.35, lw = 0.9)
            end
            plot_path!(p, opt.result; vehicle = cmp.vehicle, lw = 1.8)
            # Mark exact pinch point
            vp = m.pinch_vehicle_point
            op = m.pinch_obstacle_point
            if !isnan(vp[1]) && !isnan(op[1])
                plot!(
                    p, [vp[1], op[1]], [vp[2], op[2]];
                    color = :red, lw = 2.2, label = ""
                )
                scatter!(
                    p, [vp[1]], [vp[2]]; color = :yellow,
                    markerstrokecolor = :red, markersize = 5, label = ""
                )
            end
        end
        panels[i] = p
    end

    return plot(
        panels...; layout = (nrows, ncols),
        size = (ncols * panel_size[1], nrows * panel_size[2])
    )
end

"""
    plot_feasibility_map(fmap::FeasibilityMap; env=nothing, metric=:gear_changes)

Plot a 2D heatmap of parking difficulty across candidate starting positions.
`metric` can be `:gear_changes`, `:path_length`, `:min_clearance`, or `:feasible`.
"""
function plot_feasibility_map(
        fmap::FeasibilityMap;
        env::Union{Environment, Nothing} = nothing,
        metric::Symbol = :gear_changes,
        title::Union{String, Nothing} = nothing
    )
    Z = if metric == :gear_changes
        Float64[
            fmap.feasible[i, j] ? fmap.gear_changes[i, j] : NaN
                for j in 1:length(fmap.ys), i in 1:length(fmap.xs)
        ]
    elseif metric == :path_length
        Float64[
            fmap.path_length[i, j]
                for j in 1:length(fmap.ys), i in 1:length(fmap.xs)
        ]
    elseif metric == :min_clearance
        Float64[
            fmap.min_clearance[i, j]
                for j in 1:length(fmap.ys), i in 1:length(fmap.xs)
        ]
    elseif metric == :feasible
        Float64[
            fmap.feasible[i, j] ? 1.0 : 0.0
                for j in 1:length(fmap.ys), i in 1:length(fmap.xs)
        ]
    else
        throw(ArgumentError("metric must be :gear_changes, :path_length, :min_clearance, or :feasible"))
    end

    ttl = title === nothing ?
        "Feasibility Map ($(fmap.orientation), $(metric))" : title
    plt = heatmap(
        fmap.xs, fmap.ys, Z; aspect_ratio = :equal,
        xlabel = "Start x (m)", ylabel = "Start y (m)",
        title = ttl, color = :viridis, colorbar_title = String(metric),
        size = (760, 480)
    )
    if env !== nothing
        for o in env.obstacles
            _plot_rect!(
                plt, o; fillcolor = :gray, linecolor = :black,
                lw = 1, label = "", fillalpha = 0.6
            )
        end
        _plot_poly!(
            plt, spot_corners(env.spot); fillcolor = :lightgreen,
            linecolor = :green, lw = 1.5, label = "Target spot", fillalpha = 0.3
        )
    end
    return plt
end

"""
    animate_parking(env, vehicle, path; fps=10, filename="parking.gif", show=true)

Animate the vehicle driving along the planned path and export a GIF.
"""
function animate_parking(
        env::Environment, vehicle::Vehicle,
        target::Union{PlanResult, Vector{Pose}};
        fps::Int = 10, filename::String = "parking.gif",
        show::Bool = true
    )
    path = target isa PlanResult ? target.path : target
    anim = @animate for p in path
        plt = plot_scene(env, vehicle; title = "Parking Animation")
        plot_path!(plt, target; vehicle = vehicle)
        plot_pose!(plt, vehicle, p; color = :orange, label = "Vehicle")
    end
    gif(anim, filename; fps = fps, show = show)
    return filename
end

# ---------------------------------------------------------------------------
# Internal drawing helpers
# ---------------------------------------------------------------------------

function _plot_rect!(plt, r::Rectangle; kwargs...)
    cs = corners(r)
    return _plot_poly!(plt, cs; kwargs...)
end

function _plot_poly!(
        plt, poly; fillcolor = :white, linecolor = :black,
        lw = 1, label::String = "", fillalpha::Float64 = 0.4
    )
    n = length(poly)
    xs = [poly[i][1] for i in 1:n]
    ys = [poly[i][2] for i in 1:n]
    push!(xs, xs[1]); push!(ys, ys[1])
    plot!(
        plt, xs, ys; seriestype = :shape, fillcolor = fillcolor,
        linecolor = linecolor, lw = lw, label = label, fillalpha = fillalpha
    )
    return plt
end

export plot_scene, plot_pose!, plot_path!, plot_swept_area!,
    plot_clearance_profile, plot_comparison, plot_feasibility_map,
    plot_robustness!, animate_parking

end # module
