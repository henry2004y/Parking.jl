# Realistic parking analysis toolkit
#
# Provides quantitative tools for studying parking vs. leaving asymmetry,
# clearance bottlenecks, swept envelopes, sensitivity to driver execution error,
# spatial feasibility maps, and garage/aisle geometry sweeps.

using Printf: @sprintf
using Random: AbstractRNG, MersenneTwister, randn

# ---------------------------------------------------------------------------
# Clearance profile along a trajectory
# ---------------------------------------------------------------------------

"""
    ClearanceProfile

Minimum-clearance profile sampled along a maneuver:
- `arc_length`: cumulative traveled distance at each sample (m)
- `distances`: exact clearance to nearest obstacle/boundary at each sample (m)
- `details`: full [`ClearanceInfo`](@ref) at each sample
- `poses`: sampled rear-axle poses
- `pinch_index`: index where minimum clearance occurs (`0` if empty)
- `min_clearance`: minimum clearance over the entire maneuver (m)
"""
struct ClearanceProfile
    arc_length::Vector{Float64}
    distances::Vector{Float64}
    details::Vector{ClearanceInfo}
    poses::Vector{Pose}
    pinch_index::Int
    min_clearance::Float64
end

function _dense_poses(vehicle::Vehicle, env::Environment, res::PlanResult, n_sub::Int)
    isempty(res.path) && return Pose[]
    if length(res.controls) == length(res.path) - 1 && n_sub > 1
        return simulate(vehicle, res.path[1], res.controls; n_sub = n_sub)
    end
    return n_sub > 1 ? refine_path(vehicle, env, res.path; n_interp = n_sub) : copy(res.path)
end

function _dense_poses(vehicle::Vehicle, env::Environment, path::Vector{Pose}, n_sub::Int)
    isempty(path) && return Pose[]
    return n_sub > 1 ? refine_path(vehicle, env, path; n_interp = n_sub) : copy(path)
end

"""
    clearance_profile(vehicle, env, path_or_res; n_sub=4) -> ClearanceProfile

Evaluate exact minimum clearance along a planned path or [`PlanResult`](@ref)
against the real (uninflated) environment `env`. Each segment is subdivided into
`n_sub` steps to catch mid-arc pinch points (such as front bumper swing past a
garage door jamb).
"""
function clearance_profile(
        vehicle::Vehicle, env::Environment,
        target::Union{PlanResult, Vector{Pose}}; n_sub::Int = 4
    )
    poses = _dense_poses(vehicle, env, target, n_sub)
    n = length(poses)
    if n == 0
        return ClearanceProfile(Float64[], Float64[], ClearanceInfo[], Pose[], 0, NaN)
    end

    arc = Vector{Float64}(undef, n)
    dists = Vector{Float64}(undef, n)
    dets = Vector{ClearanceInfo}(undef, n)

    arc[1] = 0.0
    dets[1] = clearance_details(vehicle, poses[1], env)
    dists[1] = dets[1].distance
    best_idx = 1
    best_d = dists[1]

    for i in 2:n
        arc[i] = arc[i - 1] + _dist(poses[i - 1], poses[i])
        dets[i] = clearance_details(vehicle, poses[i], env)
        dists[i] = dets[i].distance
        if dists[i] < best_d
            best_d = dists[i]
            best_idx = i
        end
    end
    return ClearanceProfile(arc, dists, dets, poses, best_idx, best_d)
end

# ---------------------------------------------------------------------------
# Swept footprint & corner tracks (front overhang swing vs. rear wheel cut-in)
# ---------------------------------------------------------------------------

"""
    SweptFootprint

Dense vehicle body footprints and individual corner trajectories along a maneuver:
- `poses`: sampled rear-axle poses
- `footprints`: vehicle 4-corner polygon at each pose
- `front_left`, `front_right`, `rear_right`, `rear_left`: corner tracks
- `swept_area`: approximate total ground area swept by the vehicle body (m²)
"""
struct SweptFootprint
    poses::Vector{Pose}
    footprints::Vector{Vector{Tuple{Float64, Float64}}}
    front_left::Vector{Tuple{Float64, Float64}}
    front_right::Vector{Tuple{Float64, Float64}}
    rear_right::Vector{Tuple{Float64, Float64}}
    rear_left::Vector{Tuple{Float64, Float64}}
    swept_area::Float64
end

# Point-in-convex-quad test using consistent edge cross-product signs.
@inline function _point_in_quad(px::Float64, py::Float64, q::Quad)::Bool
    c1 = (q[2][1] - q[1][1]) * (py - q[1][2]) - (q[2][2] - q[1][2]) * (px - q[1][1])
    c2 = (q[3][1] - q[2][1]) * (py - q[2][2]) - (q[3][2] - q[2][2]) * (px - q[2][1])
    c3 = (q[4][1] - q[3][1]) * (py - q[3][2]) - (q[4][2] - q[3][2]) * (px - q[3][1])
    c4 = (q[1][1] - q[4][1]) * (py - q[4][2]) - (q[1][2] - q[4][2]) * (px - q[4][1])
    return (c1 >= 0 && c2 >= 0 && c3 >= 0 && c4 >= 0) ||
        (c1 <= 0 && c2 <= 0 && c3 <= 0 && c4 <= 0)
end

function _estimate_swept_area(vehicle::Vehicle, poses::Vector{Pose}; cell::Float64 = 0.12)
    isempty(poses) && return 0.0
    quads = [_footprint_tuple(vehicle, p) for p in poses]
    xmin = Inf; xmax = -Inf; ymin = Inf; ymax = -Inf
    for q in quads
        x1, x2, y1, y2 = _quad_aabb(q)
        x1 < xmin && (xmin = x1)
        x2 > xmax && (xmax = x2)
        y1 < ymin && (ymin = y1)
        y2 > ymax && (ymax = y2)
    end
    nx = max(1, ceil(Int, (xmax - xmin) / cell))
    ny = max(1, ceil(Int, (ymax - ymin) / cell))
    occupied = falses(nx, ny)
    for q in quads
        x1, x2, y1, y2 = _quad_aabb(q)
        ix1 = clamp(floor(Int, (x1 - xmin) / cell) + 1, 1, nx)
        ix2 = clamp(ceil(Int, (x2 - xmin) / cell), 1, nx)
        iy1 = clamp(floor(Int, (y1 - ymin) / cell) + 1, 1, ny)
        iy2 = clamp(ceil(Int, (y2 - ymin) / cell), 1, ny)
        for ix in ix1:ix2
            px = xmin + (ix - 0.5) * cell
            for iy in iy1:iy2
                occupied[ix, iy] && continue
                py = ymin + (iy - 0.5) * cell
                if _point_in_quad(px, py, q)
                    occupied[ix, iy] = true
                end
            end
        end
    end
    return count(occupied) * cell * cell
end

"""
    swept_footprint(vehicle, path_or_res; env=nothing, n_sub=4) -> SweptFootprint

Compute the dense vehicle footprints, individual bumper/corner tracks (revealing
front-overhang outer swing and rear inner-wheel off-tracking), and approximate
total ground area swept by the maneuver.
"""
function swept_footprint(vehicle::Vehicle, res::PlanResult; n_sub::Int = 4)
    poses = if isempty(res.path)
        Pose[]
    elseif length(res.controls) == length(res.path) - 1 && n_sub > 1
        simulate(vehicle, res.path[1], res.controls; n_sub = n_sub)
    else
        copy(res.path)
    end
    return _build_swept_footprint(vehicle, poses)
end

function swept_footprint(
        vehicle::Vehicle, path::Vector{Pose};
        env::Union{Environment, Nothing} = nothing, n_sub::Int = 4
    )
    poses = if isempty(path)
        Pose[]
    elseif env !== nothing && n_sub > 1
        refine_path(vehicle, env, path; n_interp = n_sub)
    else
        copy(path)
    end
    return _build_swept_footprint(vehicle, poses)
end

function _build_swept_footprint(vehicle::Vehicle, poses::Vector{Pose})
    n = length(poses)
    fps = Vector{Vector{Tuple{Float64, Float64}}}(undef, n)
    fl = Vector{Tuple{Float64, Float64}}(undef, n)
    fr = Vector{Tuple{Float64, Float64}}(undef, n)
    rr = Vector{Tuple{Float64, Float64}}(undef, n)
    rl = Vector{Tuple{Float64, Float64}}(undef, n)
    for (i, p) in enumerate(poses)
        t = _footprint_tuple(vehicle, p)
        fps[i] = Tuple{Float64, Float64}[t[1], t[2], t[3], t[4]]
        fl[i] = t[1]
        fr[i] = t[2]
        rr[i] = t[3]
        rl[i] = t[4]
    end
    area = _estimate_swept_area(vehicle, poses)
    return SweptFootprint(poses, fps, fl, fr, rr, rl, area)
end

# ---------------------------------------------------------------------------
# Comprehensive maneuver metrics
# ---------------------------------------------------------------------------

"""
    ManeuverMetrics

Quantitative summary of a planned parking or leaving maneuver:
- `success`, `status`: planning outcome
- `total_length`, `forward_length`, `reverse_length`: path distances (m)
- `gear_changes`: number of forward ↔ reverse direction switches (K-turns)
- `min_clearance`, `mean_clearance`: exact clearance to nearest obstacle/wall (m)
- `pinch_corner`, `pinch_obstacle`, `pinch_pose`, `pinch_vehicle_point`, `pinch_obstacle_point`:
  where the tightest squeeze occurs
- `steering_effort`: cumulative absolute steering-angle change `∑|Δδ|` (rad)
- `max_steer_used`: peak steering angle magnitude (rad)
- `duration`: total maneuver time (s)
- `swept_area`: approximate floor area swept by the vehicle body (m²)
- `expanded`: search nodes expanded by the planner
"""
struct ManeuverMetrics
    success::Bool
    status::PlanStatus
    total_length::Float64
    forward_length::Float64
    reverse_length::Float64
    gear_changes::Int
    min_clearance::Float64
    mean_clearance::Float64
    pinch_corner::Symbol
    pinch_obstacle::Int
    pinch_pose::Union{Pose, Nothing}
    pinch_vehicle_point::Tuple{Float64, Float64}
    pinch_obstacle_point::Tuple{Float64, Float64}
    steering_effort::Float64
    max_steer_used::Float64
    duration::Float64
    swept_area::Float64
    expanded::Int
end

function Base.show(io::IO, m::ManeuverMetrics)
    if !m.success
        print(io, "ManeuverMetrics(FAILED: $(m.status), expanded=$(m.expanded))")
        return
    end
    obs_str = m.pinch_obstacle == 0 ? "bounds" : "obstacle #$(m.pinch_obstacle)"
    println(io, "ManeuverMetrics (SUCCESS):")
    println(
        io, @sprintf(
            "  Path length    : %.2f m (fwd: %.2f m, rev: %.2f m)",
            m.total_length, m.forward_length, m.reverse_length
        )
    )
    println(
        io, @sprintf(
            "  Gear changes   : %d   |  Duration: %.1f s  |  Swept area: %.1f m²",
            m.gear_changes, m.duration, m.swept_area
        )
    )
    println(
        io, @sprintf(
            "  Min clearance  : %.3f m (mean: %.3f m) at %s vs %s",
            m.min_clearance, m.mean_clearance, m.pinch_corner, obs_str
        )
    )
    return print(
        io, @sprintf(
            "  Steering effort: %.1f° (peak: %.1f°)  |  Search nodes: %d",
            rad2deg(m.steering_effort), rad2deg(m.max_steer_used), m.expanded
        )
    )
end

function _extract_controls(vehicle::Vehicle, path::Vector{Pose}, dt::Float64)
    n = length(path)
    n <= 1 && return Control[]
    return Control[_infer_control(vehicle, path[i], path[i + 1], dt) for i in 1:(n - 1)]
end

"""
    analyze_maneuver(vehicle, env, res::PlanResult; n_sub=4) -> ManeuverMetrics
    analyze_maneuver(vehicle, env, path::Vector{Pose}; dt=0.5, n_sub=4) -> ManeuverMetrics

Compute comprehensive realism metrics for a parking or leaving maneuver against
the real environment `env`: distance breakdown, K-turn / gear-change count,
exact minimum clearance & pinch-point location, steering effort, swept area, and
search effort.
"""
function analyze_maneuver(
        vehicle::Vehicle, env::Environment, res::PlanResult;
        n_sub::Int = 4
    )
    if res.status != SUCCESS || isempty(res.path)
        return ManeuverMetrics(
            false, res.status, NaN, NaN, NaN, 0,
            NaN, NaN, :none, -1, nothing, (NaN, NaN), (NaN, NaN),
            NaN, NaN, NaN, NaN, res.expanded
        )
    end
    controls = length(res.controls) == length(res.path) - 1 ?
        res.controls : _extract_controls(vehicle, res.path, 0.5)
    return _compute_metrics(vehicle, env, res.path, controls, res.expanded, n_sub)
end

function analyze_maneuver(
        vehicle::Vehicle, env::Environment, path::Vector{Pose};
        dt::Float64 = 0.5, n_sub::Int = 4
    )
    if isempty(path)
        return ManeuverMetrics(
            false, NO_PATH_FOUND, NaN, NaN, NaN, 0,
            NaN, NaN, :none, -1, nothing, (NaN, NaN), (NaN, NaN),
            NaN, NaN, NaN, NaN, 0
        )
    end
    controls = _extract_controls(vehicle, path, dt)
    return _compute_metrics(vehicle, env, path, controls, 0, n_sub)
end

function _compute_metrics(
        vehicle::Vehicle, env::Environment, path::Vector{Pose},
        controls::Vector{Control}, expanded::Int, n_sub::Int
    )
    fwd_len = 0.0
    rev_len = 0.0
    gear_changes = 0
    prev_dir = 0
    steer_effort = 0.0
    max_steer_used = 0.0
    total_dur = 0.0
    prev_δ = 0.0
    has_prev_δ = false

    for c in controls
        seg = abs(c.v) * c.dt
        total_dur += c.dt
        if seg > 1.0e-9
            dir = c.v >= 0.0 ? 1 : -1
            if dir > 0
                fwd_len += seg
            else
                rev_len += seg
            end
            if prev_dir != 0 && dir != prev_dir
                gear_changes += 1
            end
            prev_dir = dir
        end
        if has_prev_δ
            steer_effort += abs(c.δ - prev_δ)
        end
        prev_δ = c.δ
        has_prev_δ = true
        abs(c.δ) > max_steer_used && (max_steer_used = abs(c.δ))
    end
    total_len = fwd_len + rev_len

    dense = if !isempty(controls) && n_sub > 1
        simulate(vehicle, path[1], controls; n_sub = n_sub)
    else
        path
    end

    # Clearance profile over dense poses
    n = length(dense)
    best_d = Inf
    best_info = clearance_details(vehicle, dense[1], env)
    best_pose = dense[1]
    sum_d = 0.0
    for p in dense
        info = clearance_details(vehicle, p, env)
        sum_d += info.distance
        if info.distance < best_d
            best_d = info.distance
            best_info = info
            best_pose = p
        end
    end
    mean_d = sum_d / max(n, 1)
    area = _estimate_swept_area(vehicle, dense)

    return ManeuverMetrics(
        true, SUCCESS, total_len, fwd_len, rev_len,
        gear_changes, best_d, mean_d,
        best_info.corner, best_info.obstacle_index,
        best_pose, best_info.vehicle_point, best_info.obstacle_point,
        steer_effort, max_steer_used, total_dur, area, expanded
    )
end

# ---------------------------------------------------------------------------
# Robustness / Perturbation analysis (Why leaving is easier than parking!)
# ---------------------------------------------------------------------------

"""
    RobustnessResult

Result of Monte Carlo perturbation analysis ([`robustness_analysis`](@ref)),
measuring how forgiving a maneuver is to human initial-alignment and steering
errors:
- `n_trials`, `n_safe`, `survival_rate`: fraction of perturbed rollouts that
  remain completely collision-free
- `mean_min_clearance`, `worst_clearance`: clearance statistics across trials (m)
- `mean_final_pos_error`, `mean_final_θ_error`: average endpoint drift (m, rad)
- `sample_trajectories`, `sample_safe`: subset of perturbed trajectories and
  their collision status (for plotting perturbation funnels)
"""
struct RobustnessResult
    n_trials::Int
    n_safe::Int
    survival_rate::Float64
    mean_min_clearance::Float64
    worst_clearance::Float64
    mean_final_pos_error::Float64
    mean_final_θ_error::Float64
    sample_trajectories::Vector{Vector{Pose}}
    sample_safe::Vector{Bool}
end

function Base.show(io::IO, r::RobustnessResult)
    return print(
        io, @sprintf(
            "RobustnessResult(safe=%d/%d [%.1f%%], mean_min_clr=%.3f m, worst=%.3f m, final_err=%.2f m / %.1f°)",
            r.n_safe, r.n_trials, 100 * r.survival_rate,
            r.mean_min_clearance, r.worst_clearance,
            r.mean_final_pos_error, rad2deg(r.mean_final_θ_error)
        )
    )
end

"""
    robustness_analysis(vehicle, env, res::PlanResult;
                        n_trials=100, pos_std=0.08, θ_std=deg2rad(2.5),
                        steer_std=deg2rad(1.5), n_sub=3, max_samples=24,
                        rng=MersenneTwister(42)) -> RobustnessResult

Quantify how forgiving a planned maneuver is to realistic human execution error
by perturbing the initial pose `(Δx, Δy, Δθ)` and steering angles `(Δδ)` across
`n_trials` open-loop rollouts and checking collision survival in `env`.

In tight garages, **entering** (threading a narrow doorway) typically suffers far
more collisions under small errors than **leaving** (expanding into an open
driveway/alley), even when the nominal paths are exact time-reversals of one
another.
"""
function robustness_analysis(
        vehicle::Vehicle, env::Environment, res::PlanResult;
        n_trials::Int = 100,
        pos_std::Real = 0.08,
        θ_std::Real = deg2rad(2.5),
        steer_std::Real = deg2rad(1.5),
        n_sub::Int = 3,
        max_samples::Int = 24,
        rng::AbstractRNG = MersenneTwister(42)
    )
    if res.status != SUCCESS || isempty(res.path)
        return RobustnessResult(0, 0, 0.0, NaN, NaN, NaN, NaN, Vector{Pose}[], Bool[])
    end
    controls = length(res.controls) == length(res.path) - 1 ?
        res.controls : _extract_controls(vehicle, res.path, 0.5)
    start_nom = res.path[1]
    goal_nom = res.path[end]

    n_safe = 0
    sum_min_clr = 0.0
    worst_clr = Inf
    sum_pos_err = 0.0
    sum_θ_err = 0.0
    samples = Vector{Vector{Pose}}()
    sample_flags = Bool[]

    pstd = Float64(pos_std)
    tstd = Float64(θ_std)
    sstd = Float64(steer_std)

    for trial in 1:n_trials
        dx = pstd * randn(rng)
        dy = pstd * randn(rng)
        dθ = tstd * randn(rng)
        steer_bias = 0.6 * sstd * randn(rng)

        cur = Pose(start_nom.x + dx, start_nom.y + dy, start_nom.θ + dθ)
        keep = trial <= max_samples
        traj = keep ? Pose[cur] : Pose[]

        trial_min_clr = min_clearance(vehicle, cur, env)
        safe = trial_min_clr > 0.0

        for ctrl in controls
            δ_noisy = clamp(
                ctrl.δ + steer_bias + 0.8 * sstd * randn(rng),
                -vehicle.max_steer, vehicle.max_steer
            )
            sub_dt = ctrl.dt / n_sub
            for _ in 1:n_sub
                cur = step_vehicle(vehicle, cur, ctrl.v, δ_noisy, sub_dt)
                keep && push!(traj, cur)
                if is_collision(vehicle, cur, env)
                    safe = false
                    trial_min_clr = 0.0
                elseif trial_min_clr > 0.0
                    c = min_clearance(vehicle, cur, env)
                    c < trial_min_clr && (trial_min_clr = c)
                end
            end
        end

        if safe
            n_safe += 1
        end
        sum_min_clr += trial_min_clr
        trial_min_clr < worst_clr && (worst_clr = trial_min_clr)
        sum_pos_err += _dist(cur, goal_nom)
        sum_θ_err += abs(_angle_diff(cur.θ, goal_nom.θ))

        if keep
            push!(samples, traj)
            push!(sample_flags, safe)
        end
    end

    rate = n_trials > 0 ? n_safe / n_trials : 0.0
    return RobustnessResult(
        n_trials, n_safe, rate,
        sum_min_clr / max(n_trials, 1),
        n_trials > 0 ? worst_clr : NaN,
        sum_pos_err / max(n_trials, 1),
        sum_θ_err / max(n_trials, 1),
        samples, sample_flags
    )
end

# ---------------------------------------------------------------------------
# Multi-option strategy comparison (Nose-in vs Back-in vs Leave vs Reversed)
# ---------------------------------------------------------------------------

"""
    StrategyOption

One candidate parking or leaving strategy evaluated by
[`compare_parking_strategies`](@ref):
- `name`: descriptive label (e.g. `"Park nose-in"`, `"Park back-in"`, `"Leave (back out)"`)
- `kind`: `:park` or `:leave`
- `result`: [`PlanResult`](@ref)
- `metrics`: [`ManeuverMetrics`](@ref)
- `robustness`: optional [`RobustnessResult`](@ref) (or `nothing` if disabled)
"""
struct StrategyOption
    name::String
    kind::Symbol
    result::PlanResult
    metrics::ManeuverMetrics
    robustness::Union{RobustnessResult, Nothing}
end

"""
    StrategyComparison

Side-by-side comparison of parking and leaving strategies on the same
environment and vehicle, returned by [`compare_parking_strategies`](@ref).
"""
struct StrategyComparison
    env::Environment
    vehicle::Vehicle
    street_pose::Pose
    options::Vector{StrategyOption}
end

function Base.show(io::IO, cmp::StrategyComparison)
    println(io, "StrategyComparison ($(length(cmp.options)) options):")
    println(io, "  Strategy                         | Status  | Gears | Len(m) | MinClr(m) | Swept(m²) | Nodes  | Safe%")
    println(io, "  ---------------------------------+---------+-------+--------+-----------+-----------+--------+------")
    for opt in cmp.options
        m = opt.metrics
        if m.success
            rob = opt.robustness === nothing ? "   -  " :
                @sprintf("%5.1f%%", 100 * opt.robustness.survival_rate)
            println(
                io, @sprintf(
                    "  %-32s | %-7s | %5d | %6.2f | %9.3f | %9.1f | %6d | %s",
                    opt.name, "OK", m.gear_changes, m.total_length,
                    m.min_clearance, m.swept_area, m.expanded, rob
                )
            )
        else
            println(
                io, @sprintf(
                    "  %-32s | %-7s |     - |      - |         - |         - | %6d |    - ",
                    opt.name, String(m.status)[1:min(7, end)], m.expanded
                )
            )
        end
    end
    return
end

"""
    compare_parking_strategies(vehicle, env, street_pose;
                               include_reversed_exit=true,
                               check_robustness=true,
                               exit_region=nothing,
                               n_trials=60, pos_std=0.08,
                               θ_std=deg2rad(2.5), steer_std=deg2rad(1.5),
                               rng=MersenneTwister(42),
                               planner_kwargs...) -> StrategyComparison

Plan, analyze, and compare the major real-world parking and leaving strategies
between `street_pose` (on the driveway/lane, geometric-center coordinates) and
`env.spot`:

1. **Park nose-in** (`orientation = :spot`)
2. **Park back-in** (`orientation = :reverse`)
3. **Park nose-in (reversed exit)** via [`plan_park_via_leave`](@ref)
4. **Park back-in (reversed exit)** via [`plan_park_via_leave`](@ref)
5. **Leave from nose-in** (`plan_leave` back out to `street_pose`)
6. **Leave from back-in** (`plan_leave` drive out to `street_pose`)
7. Optional **Leave to open aisle** if `exit_region` is supplied.

Each option is evaluated with [`analyze_maneuver`](@ref) and optionally
[`robustness_analysis`](@ref), making it easy to compare K-turns, clearance
margins, search effort, and human-error tolerance side by side.
"""
function compare_parking_strategies(
        vehicle::Vehicle, env::Environment, street_pose::Pose;
        include_reversed_exit::Bool = true,
        check_robustness::Bool = true,
        exit_region = nothing,
        exit_heuristic = nothing,
        n_trials::Int = 60,
        pos_std::Real = 0.08,
        θ_std::Real = deg2rad(2.5),
        steer_std::Real = deg2rad(1.5),
        rng::AbstractRNG = MersenneTwister(42),
        planner_kwargs...
    )
    options = StrategyOption[]
    c = env.spot.center
    spot_nose_in = c
    spot_back_in = Pose(c.x, c.y, mod2pi(c.θ + π))

    function _eval(name::String, kind::Symbol, res::PlanResult)
        m = analyze_maneuver(vehicle, env, res)
        rob = if check_robustness && res.status == SUCCESS
            robustness_analysis(
                vehicle, env, res;
                n_trials = n_trials, pos_std = pos_std,
                θ_std = θ_std, steer_std = steer_std,
                rng = MersenneTwister(rand(rng, UInt))
            )
        else
            nothing
        end
        return push!(options, StrategyOption(name, kind, res, m, rob))
    end

    _eval(
        "Park nose-in", :park,
        plan_park(vehicle, env, street_pose; orientation = :spot, planner_kwargs...)
    )

    _eval(
        "Park back-in", :park,
        plan_park(vehicle, env, street_pose; orientation = :reverse, planner_kwargs...)
    )

    if include_reversed_exit
        _eval(
            "Park nose-in (via reversed exit)", :park,
            plan_park_via_leave(vehicle, env, street_pose; orientation = :spot, planner_kwargs...)
        )
        _eval(
            "Park back-in (via reversed exit)", :park,
            plan_park_via_leave(vehicle, env, street_pose; orientation = :reverse, planner_kwargs...)
        )
    end

    _eval(
        "Leave from nose-in (to street)", :leave,
        plan_leave(vehicle, env, spot_nose_in; goal = street_pose, planner_kwargs...)
    )

    _eval(
        "Leave from back-in (to street)", :leave,
        plan_leave(vehicle, env, spot_back_in; goal = street_pose, planner_kwargs...)
    )

    if exit_region !== nothing
        _eval(
            "Leave nose-in (any open exit)", :leave,
            plan_leave(
                vehicle, env, spot_nose_in; exit_region = exit_region,
                exit_heuristic = exit_heuristic, planner_kwargs...
            )
        )
        _eval(
            "Leave back-in (any open exit)", :leave,
            plan_leave(
                vehicle, env, spot_back_in; exit_region = exit_region,
                exit_heuristic = exit_heuristic, planner_kwargs...
            )
        )
    end

    return StrategyComparison(env, vehicle, street_pose, options)
end

# ---------------------------------------------------------------------------
# Spatial feasibility & difficulty map ("Where should I start my turn?")
# ---------------------------------------------------------------------------

"""
    FeasibilityMap

2D spatial grid of parking difficulty across candidate starting positions `(x, y)`
at heading `θ`, returned by [`feasibility_map`](@ref):
- `xs`, `ys`: grid coordinates (m)
- `θ`: starting heading (rad)
- `orientation`: target orientation (`:spot`, `:reverse`, or `:either`)
- `feasible`: `Matrix{Bool}` (`length(xs) × length(ys)`)
- `gear_changes`: `Matrix{Int}` (`-1` when infeasible)
- `path_length`: `Matrix{Float64}` (`NaN` when infeasible)
- `min_clearance`: `Matrix{Float64}` (`NaN` when infeasible)
- `expanded`: `Matrix{Int}`
"""
struct FeasibilityMap
    xs::Vector{Float64}
    ys::Vector{Float64}
    θ::Float64
    orientation::Symbol
    feasible::Matrix{Bool}
    gear_changes::Matrix{Int}
    path_length::Matrix{Float64}
    min_clearance::Matrix{Float64}
    expanded::Matrix{Int}
end

"""
    feasibility_map(vehicle, env, xs, ys; θ=0.0, orientation=:spot,
                    via_leave=false, max_expand=25000, planner_kwargs...) -> FeasibilityMap

Sweep a 2D grid of candidate starting positions `(x, y)` at heading `θ` and
record whether parking succeeds, how many gear shifts (K-turns) are needed,
total path length, and minimum clearance. Set `via_leave=true` to use
[`plan_park_via_leave`](@ref) for faster, more reliable solving of tight doorways.

Use this to visualize the "sweet spot" zone in your driveway or alley where a
single-turn entry succeeds versus positions that force multi-point K-turns.
"""
function feasibility_map(
        vehicle::Vehicle, env::Environment, xs, ys;
        θ::Real = 0.0,
        orientation::Symbol = :spot,
        via_leave::Bool = false,
        max_expand::Int = 25000,
        planner_kwargs...
    )
    xv = Float64.(collect(xs))
    yv = Float64.(collect(ys))
    nx, ny = length(xv), length(yv)
    feas = falses(nx, ny)
    gears = fill(-1, nx, ny)
    plen = fill(NaN, nx, ny)
    mclr = fill(NaN, nx, ny)
    exps = zeros(Int, nx, ny)
    θf = Float64(θ)

    for (ix, x) in enumerate(xv)
        for (iy, y) in enumerate(yv)
            res = if via_leave
                plan_park_via_leave(
                    vehicle, env, Pose(x, y, θf);
                    orientation = orientation,
                    max_expand = max_expand,
                    planner_kwargs...
                )
            else
                plan_park(
                    vehicle, env, Pose(x, y, θf);
                    orientation = orientation,
                    max_expand = max_expand,
                    planner_kwargs...
                )
            end
            exps[ix, iy] = res.expanded
            if res.status == SUCCESS
                m = analyze_maneuver(vehicle, env, res; n_sub = 2)
                feas[ix, iy] = true
                gears[ix, iy] = m.gear_changes
                plen[ix, iy] = m.total_length
                mclr[ix, iy] = m.min_clearance
            end
        end
    end
    return FeasibilityMap(xv, yv, θf, orientation, feas, gears, plen, mclr, exps)
end

# ---------------------------------------------------------------------------
# Garage / aisle geometry sensitivity sweep
# ---------------------------------------------------------------------------

"""
    GeometrySweep

Results of sweeping a geometric parameter (such as garage `door_width` or
`aisle_width`) across parking orientations, returned by [`geometry_sweep`](@ref).
"""
struct GeometrySweep
    param_name::String
    values::Vector{Float64}
    orientations::Vector{Symbol}
    metrics::Dict{Symbol, Vector{ManeuverMetrics}}
end

function Base.show(io::IO, sw::GeometrySweep)
    println(io, "GeometrySweep($(sw.param_name), $(length(sw.values)) values):")
    header = @sprintf("  %10s", sw.param_name)
    for ori in sw.orientations
        header *= @sprintf(" | %-24s", String(ori))
    end
    println(io, header)
    for (i, v) in enumerate(sw.values)
        row = @sprintf("  %10.2f", v)
        for ori in sw.orientations
            m = sw.metrics[ori][i]
            if m.success
                row *= @sprintf(
                    " | OK %dg %5.1fm clr=%.2fm",
                    m.gear_changes, m.total_length, m.min_clearance
                )
            else
                row *= @sprintf(" | %-24s", "FAIL ($(m.status))")
            end
        end
        println(io, row)
    end
    return
end

"""
    geometry_sweep(env_builder, values, vehicle, start;
                   param_name="parameter", orientations=(:spot, :reverse),
                   via_leave=false, max_expand=40000, planner_kwargs...) -> GeometrySweep

Evaluate how parking difficulty changes as an environment parameter varies (for
example, sweeping `door_width` or `aisle_width` in [`garage_parking`](@ref)).
`env_builder(val)` must return an `Environment` (or `(Environment, Vehicle)`).
Set `via_leave=true` to plan via [`plan_park_via_leave`](@ref) for smoother
sweeps through very tight doorways.
"""
function geometry_sweep(
        env_builder, values, vehicle::Vehicle, start::Pose;
        param_name::String = "parameter",
        orientations = (:spot, :reverse),
        via_leave::Bool = false,
        max_expand::Int = 40000,
        planner_kwargs...
    )
    vals = Float64.(collect(values))
    oris = Symbol.(collect(orientations))
    metrics_dict = Dict{Symbol, Vector{ManeuverMetrics}}()
    for ori in oris
        metrics_dict[ori] = Vector{ManeuverMetrics}(undef, length(vals))
    end

    for (i, val) in enumerate(vals)
        built = env_builder(val)
        env = built isa Tuple ? built[1] : built
        veh = built isa Tuple ? built[2] : vehicle
        for ori in oris
            res = if via_leave
                plan_park_via_leave(
                    veh, env, start;
                    orientation = ori,
                    max_expand = max_expand,
                    planner_kwargs...
                )
            else
                plan_park(
                    veh, env, start;
                    orientation = ori,
                    max_expand = max_expand,
                    planner_kwargs...
                )
            end
            metrics_dict[ori][i] = analyze_maneuver(veh, env, res; n_sub = 2)
        end
    end
    return GeometrySweep(param_name, vals, oris, metrics_dict)
end
