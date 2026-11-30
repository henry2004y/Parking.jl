# ParkingMakie
#
# Makie (and Bonito) backend for Parking. This extension is loaded
# automatically when WGLMakie.jl is loaded alongside Parking
# (WGLMakie pulls in Makie and Bonito). It provides:
#   * static plotting helpers (plot_scene!, plot_pose!, plot_path!,
#     plot_swept_area!, plot_robustness!, plot_clearance_profile,
#     plot_comparison, plot_feasibility_map, makie_scene)
#   * the interactive Bonito + WGLMakie parking-scenario designer (designer)

module ParkingMakie

using Parking
using WGLMakie
using Printf: @sprintf
const Makie = WGLMakie.Makie
const Bonito = WGLMakie.Bonito

import Parking: plot_scene!, plot_pose!, plot_path!, plot_swept_area!,
    plot_clearance_profile, plot_comparison, plot_feasibility_map,
    plot_robustness!, makie_scene, designer

# ===========================================================================
# Static plotting helpers (Makie)
# ===========================================================================

_rect_poly(r::Rectangle) = Point2f.(corners(r))
_spot_poly(s::ParkingSpot) = Point2f.(spot_corners(s))

function _rect_polys(os::Vector{Rectangle})
    return [_rect_poly(o) for o in os]
end

"""
    plot_scene!(ax::Axis, env::Environment, vehicle::Vehicle;
                show_spot=true, show_neighbors=true)

Draw the static scene (drivable bounds, obstacles, neighbor & target spots)
into an existing Makie `Axis`.
"""
function plot_scene!(
        ax::Axis, env::Environment, vehicle::Vehicle;
        show_spot::Bool = true, show_neighbors::Bool = true
    )
    poly!(
        ax, _rect_poly(env.bounds); color = (:white, 0.0),
        strokecolor = :black, strokewidth = 2, label = "Drivable area"
    )
    for o in env.obstacles
        poly!(
            ax, _rect_poly(o); color = (:gray, 0.5),
            strokecolor = :black, strokewidth = 1
        )
    end
    if show_neighbors
        for ns in env.neighbor_spots
            poly!(
                ax, _spot_poly(ns); color = (:lightgray, 0.4),
                strokecolor = :gray, strokewidth = 1
            )
        end
    end
    if show_spot
        poly!(
            ax, _spot_poly(env.spot); color = (:green, 0.25),
            strokecolor = :green, strokewidth = 1.5, label = "Target spot"
        )
    end
    return ax
end

"""
    plot_pose!(ax::Axis, vehicle::Vehicle, pose::Pose; color=:red, label="", show_heading=true)

Draw the vehicle footprint at `pose` (rear-axle-center reference) into `ax`,
with a front bumper accent so nose-in vs. back-in orientation is visible.
"""
function plot_pose!(
        ax::Axis, vehicle::Vehicle, pose::Pose;
        color = :red, label::String = "", show_heading::Bool = true
    )
    fp = footprint(vehicle, pose)
    poly!(
        ax, Point2f.(fp);
        color = (color, 0.45), strokecolor = color, strokewidth = 1.2,
        label = label
    )
    if show_heading
        lines!(ax, Point2f[fp[1], fp[2]]; color = color, linewidth = 2.8)
        fmx = Float32(0.5 * (fp[1][1] + fp[2][1]))
        fmy = Float32(0.5 * (fp[1][2] + fp[2][2]))
        lines!(
            ax, Point2f[(Float32(pose.x), Float32(pose.y)), (fmx, fmy)];
            color = color, linewidth = 1.2
        )
    end
    return ax
end

"""
    plot_path!(ax::Axis, path; vehicle=nothing, color=:blue, lw=1.5, label="Planned path")
    plot_path!(ax::Axis, res::PlanResult; vehicle=nothing, color_by_gear=true, kwargs...)

Draw a planned path (rear-axle-center poses) and start/goal outlines into `ax`.
"""
function plot_path!(
        ax::Axis, path::Vector{Pose}; vehicle = nothing,
        color = :blue, lw::Float64 = 1.5,
        label::String = "Planned path"
    )
    if !isempty(path)
        xs = Float32[p.x for p in path]
        ys = Float32[p.y for p in path]
        lines!(
            ax, xs, ys; color = color, linewidth = lw,
            linestyle = :dash, label = label
        )
    end
    if vehicle !== nothing && !isempty(path)
        plot_pose!(ax, vehicle, path[1]; color = :green, label = "Start")
        plot_pose!(ax, vehicle, path[end]; color = :red, label = "Goal")
    end
    return ax
end

function plot_path!(
        ax::Axis, res::PlanResult; vehicle = nothing,
        color = :blue, reverse_color = :purple,
        lw::Float64 = 1.8, color_by_gear::Bool = true,
        label::String = "Planned path"
    )
    isempty(res.path) && return ax
    if !color_by_gear || length(res.controls) != length(res.path) - 1
        return plot_path!(
            ax, res.path; vehicle = vehicle, color = color,
            lw = lw, label = label
        )
    end
    cusps = Point2f[]
    prev_dir = 0
    for (i, c) in enumerate(res.controls)
        dir = c.v >= 0.0 ? 1 : -1
        p1, p2 = res.path[i], res.path[i + 1]
        lines!(
            ax, Float32[p1.x, p2.x], Float32[p1.y, p2.y];
            color = dir > 0 ? color : reverse_color,
            linewidth = lw,
            linestyle = dir > 0 ? :solid : :dash
        )
        if prev_dir != 0 && dir != prev_dir
            push!(cusps, Point2f(p1.x, p1.y))
        end
        prev_dir = dir
    end
    if !isempty(cusps)
        scatter!(
            ax, cusps; marker = :diamond, markersize = 10,
            color = :orange, strokecolor = :black, strokewidth = 1
        )
    end
    if vehicle !== nothing
        plot_pose!(ax, vehicle, res.path[1]; color = :green, label = "Start")
        plot_pose!(ax, vehicle, res.path[end]; color = :red, label = "Goal")
    end
    return ax
end

"""
    plot_swept_area!(ax::Axis, vehicle, target; n_sub=3, color=:steelblue, show_corners=true)

Overlay the vehicle's swept body corridor and corner trajectories onto `ax`.
"""
function plot_swept_area!(
        ax::Axis, vehicle::Vehicle,
        target::Union{PlanResult, Vector{Pose}};
        n_sub::Int = 3, color = :steelblue,
        alpha::Float64 = 0.08, show_corners::Bool = true
    )
    sf = swept_footprint(vehicle, target; n_sub = n_sub)
    isempty(sf.footprints) && return ax
    polys = [Point2f.(fp) for fp in sf.footprints]
    poly!(
        ax, polys; color = (color, alpha), strokecolor = (color, 0.2),
        strokewidth = 0.5
    )
    if show_corners
        lines!(ax, Point2f.(sf.front_left); color = :darkorange, linewidth = 1.0, linestyle = :dot)
        lines!(ax, Point2f.(sf.front_right); color = :darkorange, linewidth = 1.0, linestyle = :dot)
        lines!(ax, Point2f.(sf.rear_left); color = :teal, linewidth = 0.9, linestyle = :dot)
        lines!(ax, Point2f.(sf.rear_right); color = :teal, linewidth = 0.9, linestyle = :dot)
    end
    return ax
end

"""
    plot_robustness!(ax::Axis, rob::RobustnessResult; alpha=0.45)

Overlay perturbed Monte Carlo rollouts onto `ax` (green = safe, red = collided).
"""
function plot_robustness!(
        ax::Axis, rob::RobustnessResult;
        alpha::Float64 = 0.45, lw::Float64 = 1.0
    )
    for (traj, ok) in zip(rob.sample_trajectories, rob.sample_safe)
        isempty(traj) && continue
        pts = Point2f[(Float32(p.x), Float32(p.y)) for p in traj]
        lines!(
            ax, pts; color = ok ? (:forestgreen, alpha) : (:crimson, alpha),
            linewidth = lw
        )
    end
    return ax
end

"""
    makie_scene(env::Environment, vehicle::Vehicle; kwargs...) -> Figure

Create a new `Makie.Figure` showing the static scene.
"""
function makie_scene(env::Environment, vehicle::Vehicle; kwargs...)
    fig = Figure()
    ax = Axis(
        fig[1, 1]; aspect = DataAspect(), xlabel = "x (m)",
        ylabel = "y (m)", title = "Parking Scene"
    )
    plot_scene!(ax, env, vehicle; kwargs...)
    return fig
end

"""
    plot_clearance_profile(vehicle, env, target; backend=:makie, kwargs...)
    plot_clearance_profile(cmp::StrategyComparison; kwargs...) -> Figure

Plot minimum clearance along a maneuver or compare clearance profiles across
a [`StrategyComparison`](@ref) in a Makie `Figure`.
"""
function plot_clearance_profile(
        vehicle::Vehicle, env::Environment,
        target::Union{PlanResult, Vector{Pose}};
        n_sub::Int = 4, safety_line::Float64 = 0.15,
        title::String = "Minimum Clearance Profile"
    )
    prof = clearance_profile(vehicle, env, target; n_sub = n_sub)
    fig = Figure(; size = (760, 380))
    ax = Axis(
        fig[1, 1]; xlabel = "Traveled distance (m)",
        ylabel = "Min clearance (m)", title = title
    )
    if !isempty(prof.arc_length)
        lines!(
            ax, prof.arc_length, prof.distances; linewidth = 2,
            color = :royalblue, label = "Clearance"
        )
        if safety_line > 0
            hlines!(
                ax, [safety_line]; color = :red, linestyle = :dash,
                label = @sprintf("Margin (%.2f m)", safety_line)
            )
        end
        idx = prof.pinch_index
        if idx > 0
            info = prof.details[idx]
            scatter!(
                ax, [prof.arc_length[idx]], [prof.distances[idx]];
                color = :red, markersize = 10,
                label = @sprintf("Pinch: %.3f m (%s)", info.distance, info.corner)
            )
        end
        axislegend(ax; position = :rt)
    end
    return fig
end

function plot_clearance_profile(
        cmp::StrategyComparison; n_sub::Int = 4,
        safety_line::Float64 = 0.15,
        title::String = "Clearance Profile Comparison"
    )
    fig = Figure(; size = (860, 420))
    ax = Axis(
        fig[1, 1]; xlabel = "Traveled distance (m)",
        ylabel = "Min clearance (m)", title = title
    )
    for opt in cmp.options
        opt.metrics.success || continue
        prof = clearance_profile(cmp.vehicle, cmp.env, opt.result; n_sub = n_sub)
        isempty(prof.arc_length) && continue
        lines!(ax, prof.arc_length, prof.distances; linewidth = 2, label = opt.name)
    end
    if safety_line > 0
        hlines!(
            ax, [safety_line]; color = :black, linestyle = :dash,
            label = @sprintf("Margin (%.2f m)", safety_line)
        )
    end
    Legend(fig[1, 2], ax)
    return fig
end

"""
    plot_comparison(cmp::StrategyComparison; show_swept=true, show_robustness=true, ncols=2) -> Figure

Render a multi-panel Makie `Figure` comparing all options in `cmp`.
"""
function plot_comparison(
        cmp::StrategyComparison;
        show_swept::Bool = true,
        show_robustness::Bool = true,
        ncols::Int = 2
    )
    n = length(cmp.options)
    nrows = cld(n, ncols)
    fig = Figure(; size = (ncols * 460, nrows * 360))
    for (i, opt) in enumerate(cmp.options)
        r = cld(i, ncols)
        c = mod1(i, ncols)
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
        ax = Axis(
            fig[r, c]; aspect = DataAspect(), title = ttl,
            xlabel = "x (m)", ylabel = "y (m)"
        )
        plot_scene!(ax, cmp.env, cmp.vehicle)
        if m.success
            if show_swept
                plot_swept_area!(
                    ax, cmp.vehicle, opt.result; n_sub = 2,
                    show_corners = false, alpha = 0.06
                )
            end
            if show_robustness && opt.robustness !== nothing
                plot_robustness!(ax, opt.robustness; alpha = 0.35, lw = 0.9)
            end
            plot_path!(ax, opt.result; vehicle = cmp.vehicle, lw = 1.8)
            vp = m.pinch_vehicle_point
            op = m.pinch_obstacle_point
            if !isnan(vp[1]) && !isnan(op[1])
                lines!(ax, Point2f[vp, op]; color = :red, linewidth = 2.2)
                scatter!(
                    ax, [Point2f(vp)]; color = :yellow, strokecolor = :red,
                    strokewidth = 1.5, markersize = 9
                )
            end
        end
    end
    return fig
end

"""
    plot_feasibility_map(fmap::FeasibilityMap; env=nothing, metric=:gear_changes) -> Figure

Render a 2D feasibility/difficulty heatmap in a Makie `Figure`.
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
                for i in 1:length(fmap.xs), j in 1:length(fmap.ys)
        ]
    elseif metric == :path_length
        copy(fmap.path_length)
    elseif metric == :min_clearance
        copy(fmap.min_clearance)
    elseif metric == :feasible
        Float64.(fmap.feasible)
    else
        throw(ArgumentError("metric must be :gear_changes, :path_length, :min_clearance, or :feasible"))
    end
    ttl = title === nothing ?
        "Feasibility Map ($(fmap.orientation), $(metric))" : title
    fig = Figure(; size = (780, 480))
    ax = Axis(
        fig[1, 1]; aspect = DataAspect(), xlabel = "Start x (m)",
        ylabel = "Start y (m)", title = ttl
    )
    hm = heatmap!(ax, fmap.xs, fmap.ys, Z; colormap = :viridis)
    Colorbar(fig[1, 2], hm; label = String(metric))
    if env !== nothing
        for o in env.obstacles
            poly!(
                ax, _rect_poly(o); color = (:gray, 0.6),
                strokecolor = :black, strokewidth = 1
            )
        end
        poly!(
            ax, _spot_poly(env.spot); color = (:green, 0.3),
            strokecolor = :green, strokewidth = 1.5
        )
    end
    return fig
end

# ===========================================================================
# Interactive designer (Bonito + Makie / WGLMakie)
# ===========================================================================

"""
    designer(; vehicle=sedan(),
               bounds=Rectangle(0.0, 0.0, 24.0, 12.0, 0.0)) -> Bonito.App

Build an interactive parking-scenario designer with preset garage & lot scenes,
park-in (nose-in / back-in / either / via reversed exit) and leave planning modes,
swept-corridor display, and live maneuver metrics.
"""
function designer(;
        vehicle::Vehicle = sedan(),
        bounds::Rectangle = Rectangle(0.0, 0.0, 24.0, 12.0, 0.0)
    )
    # ----- state -----
    tool = Observable("spot")
    plan_mode = Observable("Park nose-in")
    spot = Observable{Union{ParkingSpot, Nothing}}(nothing)
    start_pose = Observable{Union{Pose, Nothing}}(nothing)
    obstacles = Observable(Vector{Rectangle}())
    neighbor_spots = Observable(Vector{ParkingSpot}())
    bounds = Observable(bounds)
    polys = Observable(Vector{Vector{Point2f}}())
    path = Observable(Vector{Pose}())
    swept_polys = Observable(Vector{Vector{Point2f}}())
    anim_pose = Observable{Union{Pose, Nothing}}(nothing)
    draft = Observable(Vector{Point2f}())
    preview = Observable(Point2f(NaN, NaN))
    drag_start = Observable{Union{Point2f, Nothing}}(nothing)
    rect_prev = Observable(Point2f[])
    wall_prev = Observable(Point2f[])

    spot_len = Observable(5.0)
    spot_wid = Observable(2.4)
    spot_ang = Observable(0.0)
    clearance = Observable(0.15)

    msg = Observable("Pick a preset or draw a scene, choose a mode, then press Generate plan.")

    fig = Figure(; backgroundcolor = :white)
    ax = Axis(
        fig[1, 1]; aspect = DataAspect(), xlabel = "x (m)",
        ylabel = "y (m)", title = "Parking Designer",
        backgroundcolor = :white
    )
    _set_limits!(b) = limits!(
        ax, b.cx - b.L / 2, b.cx + b.L / 2,
        b.cy - b.W / 2, b.cy + b.W / 2
    )
    _set_limits!(bounds[])
    on(bounds) do b
        _set_limits!(b)
    end
    _reset_view!() = _set_limits!(bounds[])

    # ----- static scene (bounds, drivable area) -----
    poly!(
        ax, lift(_rect_poly, bounds); color = (:white, 0.0),
        strokecolor = :black, strokewidth = 2
    )

    # ----- swept corridor -----
    poly!(
        ax, lift(sp -> isempty(sp) ? Point2f[] : sp, swept_polys);
        color = (:steelblue, 0.08), strokecolor = (:steelblue, 0.2),
        strokewidth = 0.5
    )

    # ----- observable-driven scene elements -----
    poly!(
        ax, lift(_rect_polys, obstacles); color = (:gray, 0.5),
        strokecolor = :black, strokewidth = 1
    )
    poly!(
        ax, lift(ps -> isempty(ps) ? Point2f[] : ps, polys);
        color = (:gray, 0.5), strokecolor = :black, strokewidth = 1
    )
    poly!(
        ax, lift(s -> s === nothing ? Point2f[] : _spot_poly(s), spot);
        color = (:green, 0.25), strokecolor = :green, strokewidth = 1.5
    )
    poly!(
        ax, lift(
            p -> p === nothing ? Point2f[]
                : Point2f.(
                    footprint(
                        vehicle,
                        rear_axle_pose(vehicle, p.x, p.y, p.θ)
                    )
                ), start_pose
        );
        color = (:orange, 0.5), strokecolor = :orange, strokewidth = 1
    )

    _ns_polys(ns) = isempty(ns) ? Vector{Point2f}[] : [_spot_poly(s) for s in ns]
    poly!(
        ax, lift(_ns_polys, neighbor_spots);
        color = (:lightgray, 0.4), strokecolor = :gray, strokewidth = 1
    )

    # ----- planned path -----
    lines!(
        ax, lift(path) do p
            isempty(p) ? Point2f[] :
                Point2f.(Float32[pp.x for pp in p], Float32[pp.y for pp in p])
        end; color = :blue, linewidth = 1.8, linestyle = :dash
    )
    poly!(
        ax, lift(path) do p
            isempty(p) ? Point2f[] :
                Point2f.(footprint(vehicle, p[1]))
        end; color = (:green, 0.4), strokecolor = :green
    )
    poly!(
        ax, lift(path) do p
            isempty(p) ? Point2f[] :
                Point2f.(footprint(vehicle, p[end]))
        end; color = (:red, 0.4), strokecolor = :red
    )

    # ----- draft & drag previews -----
    lines!(
        ax, lift(draft, preview) do d, p
            isempty(d) && return Point2f[]
            isnan(p[1]) && return collect(d)
            return vcat(collect(d), [p])
        end; color = :black, linestyle = :dot, linewidth = 1.5
    )
    poly!(
        ax, lift(d -> isempty(d) ? Point2f[] : d, rect_prev);
        color = (:blue, 0.15), strokecolor = :blue, strokewidth = 1
    )
    lines!(ax, wall_prev; color = :blue, linestyle = :dash, linewidth = 1.5)

    # ----- animated vehicle marker -----
    poly!(
        ax, lift(
            p -> p === nothing ? Point2f[]
                : Point2f.(footprint(vehicle, p)), anim_pose
        );
        color = (:red, 0.7), strokecolor = :red, strokewidth = 1.5
    )

    # ----- interaction helpers -----
    _commit_rect(p1, p2) = begin
        dx = abs(p2[1] - p1[1]); dy = abs(p2[2] - p1[2])
        (dx < 0.2 && dy < 0.2) && return
        obstacles[] = vcat(
            obstacles[],
            [Rectangle((p1[1] + p2[1]) / 2, (p1[2] + p2[2]) / 2, dx, dy, 0.0)]
        )
    end
    _commit_wall(p1, p2) = begin
        dx = p2[1] - p1[1]; dy = p2[2] - p1[2]; d = sqrt(dx^2 + dy^2)
        d < 0.2 && return
        ang = atan(dy, dx)
        obstacles[] = vcat(
            obstacles[],
            [Rectangle((p1[1] + p2[1]) / 2, (p1[2] + p2[2]) / 2, d, 0.3, ang)]
        )
    end
    _commit_spot(p1, p2) = begin
        dx = p2[1] - p1[1]; dy = p2[2] - p1[2]; d = sqrt(dx^2 + dy^2)
        ang = d > 0.3 ? atan(dy, dx) : spot_ang[]
        L = d > 0.3 ? d : spot_len[]
        spot[] = ParkingSpot(Pose(p1[1], p1[2], ang), L, spot_wid[])
    end
    _commit_start(p1, p2) = begin
        dx = p2[1] - p1[1]; dy = p2[2] - p1[2]; d = sqrt(dx^2 + dy^2)
        ang = d > 0.3 ? atan(dy, dx) : 0.0
        start_pose[] = Pose(p1[1], p1[2], ang)
    end

    _finish_poly! = () -> begin
        if length(draft[]) >= 3
            polys[] = vcat(polys[], [copy(draft[])])
            draft[] = Point2f[]
            preview[] = Point2f(NaN, NaN)
            msg[] = "Polygon added ($(length(polys[])) total)."
        else
            msg[] = "Need at least 3 vertices to finish a polygon."
        end
    end

    on(events(ax).mousebutton) do event
        pos = mouseposition(ax)
        isnan(pos[1]) && return nothing
        if event.button == Mouse.left
            if event.action == Mouse.press
                if tool[] == "poly"
                    if length(draft[]) >= 3
                        d0 = draft[][1]
                        if hypot(pos[1] - d0[1], pos[2] - d0[2]) < 0.5
                            _finish_poly!()
                            return nothing
                        end
                    end
                    draft[] = vcat(draft[], [pos])
                else
                    drag_start[] = pos
                end
            else
                ds = drag_start[]
                drag_start[] = nothing
                rect_prev[] = Point2f[]
                wall_prev[] = Point2f[]
                ds === nothing && return nothing
                if tool[] == "rect"
                    _commit_rect(ds, pos)
                elseif tool[] == "wall"
                    _commit_wall(ds, pos)
                elseif tool[] == "spot"
                    _commit_spot(ds, pos)
                elseif tool[] == "start"
                    _commit_start(ds, pos)
                end
            end
        end
        return nothing
    end

    on(events(ax).mouseposition) do pos
        isnan(pos[1]) && return nothing
        ds = drag_start[]
        if ds !== nothing
            if tool[] == "rect"
                rect_prev[] = Point2f.(
                    [
                        (ds[1], ds[2]), (pos[1], ds[2]),
                        (pos[1], pos[2]), (ds[1], pos[2]),
                    ]
                )
            elseif tool[] in ("wall", "spot", "start")
                wall_prev[] = Point2f.([ds, pos])
            end
        elseif tool[] == "poly"
            preview[] = pos
        end
        return nothing
    end

    # ----- generate -----
    function _generate!()
        if spot[] === nothing
            msg[] = "Place a parking spot first (tool: Target spot)."
            return
        end
        if start_pose[] === nothing
            msg[] = "Place a start/street pose first (tool: Start pose)."
            return
        end
        env = Environment(bounds[], obstacles[], spot[], neighbor_spots[])
        mode = plan_mode[]
        res = if mode == "Park nose-in"
            plan_park(vehicle, env, start_pose[]; orientation = :spot, clearance = clearance[])
        elseif mode == "Park back-in"
            plan_park(vehicle, env, start_pose[]; orientation = :reverse, clearance = clearance[])
        elseif mode == "Park (best orientation)"
            plan_park(vehicle, env, start_pose[]; orientation = :either, clearance = clearance[])
        elseif mode == "Park via reversed exit"
            plan_park_via_leave(vehicle, env, start_pose[]; orientation = :spot, clearance = clearance[])
        elseif mode == "Leave (back out to street)"
            plan_leave(vehicle, env, spot[].center; goal = start_pose[], clearance = clearance[])
        else # "Leave (drive out from back-in)"
            c = spot[].center
            plan_leave(
                vehicle, env, Pose(c.x, c.y, mod2pi(c.θ + π));
                goal = start_pose[], clearance = clearance[]
            )
        end

        return if res.status == SUCCESS
            path[] = res.path
            sf = swept_footprint(vehicle, res; n_sub = 2)
            swept_polys[] = [Point2f.(fp) for fp in sf.footprints]
            m = analyze_maneuver(vehicle, env, res; n_sub = 2)
            msg[] = @sprintf(
                "%s: %d gears | %.1f m | min clr %.2f m (%s) | %d nodes",
                mode, m.gear_changes, m.total_length,
                m.min_clearance, m.pinch_corner, m.expanded
            )
            @async begin
                dense = refine_path(vehicle, env, res; n_interp = 3)
                for p in dense
                    anim_pose[] = p
                    sleep(1 / 25)
                end
                anim_pose[] = res.path[end]
            end
        else
            path[] = Pose[]
            swept_polys[] = Vector{Point2f}[]
            anim_pose[] = nothing
            msg[] = "Planning failed: $(res.reason)"
        end
    end

    # ----- preset scenes -----
    _DEFAULT_BOUNDS = Rectangle(0.0, 0.0, 24.0, 12.0, 0.0)
    _NONE_NS = ParkingSpot[]
    _preset_specs = [
        "Tight home garage" => () -> begin
            e, _ = garage_parking(; vehicle = vehicle)
            (e.bounds, e.spot, e.obstacles, e.neighbor_spots, Pose(-5.0, -3.2, 0.0))
        end,
        "Two-car garage (with pillar)" => () -> begin
            e, _ = garage_parking(;
                second_car = true, center_pillar = true,
                aisle_width = 7.0, vehicle = vehicle
            )
            (e.bounds, e.spot, e.obstacles, e.neighbor_spots, Pose(-5.5, -3.5, 0.0))
        end,
        "Parallel parking" => () -> (
            _DEFAULT_BOUNDS,
            ParkingSpot(Pose(0.0, 2.0, 0.0), 5.0, 2.0),
            [
                Rectangle(0.0, 3.4, 24.0, 0.4, 0.0),
                Rectangle(6.0, 2.0, 4.5, 1.8, 0.0),
                Rectangle(-6.0, 2.0, 4.5, 1.8, 0.0),
            ],
            _NONE_NS,
            Pose(-6.0, -2.0, 0.0),
        ),
        "Perpendicular parking" => () -> (
            _DEFAULT_BOUNDS,
            ParkingSpot(Pose(0.0, 3.0, π / 2), 5.0, 2.4),
            [
                Rectangle(-3.5, 3.0, 4.5, 1.8, π / 2),
                Rectangle(3.5, 3.0, 4.5, 1.8, π / 2),
                Rectangle(0.0, 5.8, 24.0, 0.4, 0.0),
            ],
            _NONE_NS,
            Pose(-5.0, -2.5, 0.0),
        ),
        "Angled parking (45°)" => () -> (
            _DEFAULT_BOUNDS,
            ParkingSpot(Pose(0.0, 2.5, π / 4), 5.0, 2.4),
            [
                Rectangle(-4.5, 2.5, 4.5, 1.8, π / 4),
                Rectangle(4.5, 2.5, 4.5, 1.8, π / 4),
                Rectangle(0.0, 5.8, 24.0, 0.4, 0.0),
            ],
            _NONE_NS,
            Pose(-6.0, -3.0, 0.0),
        ),
        "Empty lot" => () -> (
            _DEFAULT_BOUNDS,
            ParkingSpot(Pose(0.0, 0.0, 0.0), 5.0, 2.0),
            Rectangle[],
            _NONE_NS,
            Pose(-8.0, 0.0, 0.0),
        ),
    ]
    _preset_dict = Dict(k => v for (k, v) in _preset_specs)
    _preset_names = [k for (k, _) in _preset_specs]

    _apply_preset!(name::AbstractString) = begin
        spec = _preset_dict[name]
        b, s, o, ns, st = spec()
        bounds[] = b
        neighbor_spots[] = ns
        spot[] = s
        obstacles[] = o
        start_pose[] = st
        polys[] = Vector{Point2f}[]
        draft[] = Point2f[]
        preview[] = Point2f(NaN, NaN)
        path[] = Pose[]
        swept_polys[] = Vector{Point2f}[]
        anim_pose[] = nothing
        rect_prev[] = Point2f[]
        wall_prev[] = Point2f[]
        drag_start[] = nothing
        msg[] = "Preset loaded: $name"
    end

    # ----- Bonito UI -----
    _hdr(t) = Bonito.DOM.div(
        t; style = Bonito.Styles(
            "font-weight" => "bold", "margin" => "0.7rem 0 0.25rem",
            "color" => "#e5e7eb", "font-size" => "0.95rem"
        )
    )
    _cap(t) = Bonito.DOM.div(
        t; style = Bonito.Styles(
            "font-size" => "0.72rem", "color" => "#9ca3af",
            "line-height" => "1.15", "margin-bottom" => "0.15rem"
        )
    )

    _tool_item(label, name, desc) = begin
        b = Bonito.Button(label)
        on(b.value) do _
            tool[] = name; msg[] = "Tool: $label — $desc"
        end
        return Bonito.DOM.div(
            b, _cap(desc);
            style = Bonito.Styles(
                "display" => "flex",
                "flex-direction" => "column",
                "gap" => "0.12rem"
            )
        )
    end

    ui_spot = _tool_item(
        "Target spot", "spot",
        "Drag on the canvas to place the parking spot."
    )
    ui_start = _tool_item(
        "Start / street pose", "start",
        "Drag to place the vehicle's starting or street pose."
    )
    ui_rect = _tool_item(
        "Box obstacle", "rect",
        "Drag to draw a rectangular obstacle."
    )
    ui_wall = _tool_item(
        "Wall", "wall",
        "Drag to draw a thin wall segment."
    )
    ui_poly = _tool_item(
        "Polygon", "poly",
        "Click to drop vertices; click the first point again (or Finish) to close."
    )

    ui_finish = Bonito.Button("Finish polygon")
    on(ui_finish.value) do _
        _finish_poly!()
    end

    ui_reset_view = Bonito.Button("Reset view")
    on(ui_reset_view.value) do _
        _reset_view!(); msg[] = "View reset."
    end

    sl_len = Bonito.StylableSlider(3.0:0.5:8.0; value = spot_len[])
    on(sl_len.value) do v
        spot_len[] = v
    end
    sl_wid = Bonito.StylableSlider(1.5:0.1:3.5; value = spot_wid[])
    on(sl_wid.value) do v
        spot_wid[] = v
    end
    sl_ang = Bonito.StylableSlider(-180:5:180; value = 0)
    on(sl_ang.value) do v
        spot_ang[] = deg2rad(v)
    end
    sl_clr = Bonito.StylableSlider(0.0:0.05:0.5; value = clearance[])
    on(sl_clr.value) do v
        clearance[] = v
    end

    _PRESET_ACCENT = "#6366f1"
    preset_dd = Bonito.Dropdown(
        _preset_names; index = 1,
        style = Bonito.Styles(
            "background-color" => _PRESET_ACCENT,
            "color" => "white",
            "font-weight" => "bold",
            "width" => "100%",
            "padding" => "0.45rem",
            "border" => "none",
            "border-radius" => "6px",
            "cursor" => "pointer",
            "font-size" => "0.9rem"
        )
    )
    on(preset_dd.value) do name
        _apply_preset!(name)
    end

    ui_load = Bonito.Button(
        "Load scene";
        style = Bonito.Styles(
            "background-color" => _PRESET_ACCENT,
            "color" => "white",
            "font-weight" => "bold",
            "width" => "100%",
            "padding" => "0.55rem",
            "border" => "none",
            "border-radius" => "6px",
            "cursor" => "pointer",
            "font-size" => "0.95rem",
            "margin-top" => "0.25rem"
        )
    )
    on(ui_load.value) do _
        _apply_preset!(preset_dd.value[])
    end

    _mode_names = [
        "Park nose-in",
        "Park back-in",
        "Park (best orientation)",
        "Park via reversed exit",
        "Leave (back out to street)",
        "Leave (drive out from back-in)",
    ]
    mode_dd = Bonito.Dropdown(
        _mode_names; index = 1,
        style = Bonito.Styles(
            "background-color" => "#0f766e",
            "color" => "white",
            "font-weight" => "bold",
            "width" => "100%",
            "padding" => "0.45rem",
            "border" => "none",
            "border-radius" => "6px",
            "cursor" => "pointer",
            "font-size" => "0.85rem"
        )
    )
    on(mode_dd.value) do m
        plan_mode[] = m
    end

    ui_reset = Bonito.Button("Clear scene")
    on(ui_reset.value) do _
        spot[] = nothing; start_pose[] = nothing
        obstacles[] = Rectangle[]; polys[] = Vector{Point2f}[]
        draft[] = Point2f[]; preview[] = Point2f(NaN, NaN)
        path[] = Pose[]; swept_polys[] = Vector{Point2f}[]
        anim_pose[] = nothing
        rect_prev[] = Point2f[]; wall_prev[] = Point2f[]
        drag_start[] = nothing
        msg[] = "Scene cleared."
    end

    ui_gen = Bonito.Button(
        "Generate plan";
        style = Bonito.Styles(
            "background-color" => "#16a34a",
            "color" => "white",
            "font-weight" => "bold",
            "width" => "100%",
            "padding" => "0.7rem",
            "border" => "none",
            "border-radius" => "6px",
            "cursor" => "pointer",
            "font-size" => "1rem",
            "margin-top" => "0.4rem"
        )
    )
    on(ui_gen.value) do _
        _generate!()
    end

    _apply_preset!(_preset_names[1])

    left = Bonito.DOM.div(
        _hdr("Draw tools"),
        _cap(
            "Select a tool, then draw on the canvas. " *
                "Spot / Start / Box / Wall use click-drag; " *
                "Polygon uses click-to-add-points."
        ),
        ui_spot, ui_start, ui_rect, ui_wall, ui_poly,
        Bonito.DOM.div(
            ui_finish;
            style = Bonito.Styles("margin-top" => "0.3rem")
        ),
        _hdr("View"),
        ui_reset_view,
        _hdr("Parameters"),
        Bonito.Labeled(sl_len, "Spot length (m)"),
        Bonito.Labeled(sl_wid, "Spot width (m)"),
        Bonito.Labeled(sl_ang, "Spot angle (deg)"),
        Bonito.Labeled(sl_clr, "Clearance (m)"),
        Bonito.DOM.div(
            Bonito.Label(msg);
            style = Bonito.Styles(
                "color" => "#e5e7eb",
                "margin-top" => "0.4rem",
                "font-size" => "0.85rem",
                "min-height" => "2.8rem"
            )
        );
        style = "display:flex; flex-direction:column; gap:0.3rem; " *
            "padding:0.6rem; color:#e5e7eb;"
    )
    left_col = Bonito.DOM.div(
        left;
        style = "display:flex; flex-direction:column; gap:0.5rem;"
    )

    center = Bonito.DOM.div(
        fig;
        style = "display:flex; align-items:center; justify-content:center; " *
            "min-width:600px; min-height:420px;"
    )

    right = Bonito.DOM.div(
        _hdr("Preset scenes"),
        _cap("Pick a scene from the list, then press Load."),
        preset_dd,
        ui_load,
        _hdr("Maneuver mode"),
        _cap("Compare parking nose-in, backing in, reversed exit, or leaving."),
        mode_dd,
        _hdr("Scene"),
        ui_reset,
        ui_gen;
        style = "display:flex; flex-direction:column; gap:0.3rem; " *
            "padding:0.6rem; width:225px; color:#e5e7eb;"
    )

    title = Bonito.DOM.div(
        "Parking Simulator";
        style = Bonito.Styles(
            "font-size" => "1.6rem",
            "font-weight" => "bold",
            "color" => "#f9fafb",
            "margin" => "0.6rem 0 0 0.6rem"
        )
    )

    layout = Bonito.DOM.div(
        title,
        Bonito.DOM.div(
            left_col, center, right;
            style = "display:grid; grid-template-columns:270px 1fr 230px; " *
                "gap:1rem; align-items:flex-start;"
        );
        style = "display:flex; flex-direction:column; color:#e5e7eb;"
    )

    return Bonito.App() do;
        return layout
    end
end

export plot_scene!, makie_scene, designer, plot_pose!, plot_path!,
    plot_swept_area!, plot_clearance_profile, plot_comparison,
    plot_feasibility_map, plot_robustness!

end # module
