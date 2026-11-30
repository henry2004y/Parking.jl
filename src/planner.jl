# Path planning
#
# Planning uses a Hybrid-A* style search over a discrete (x, y, θ, gear) grid
# with bicycle-model circular-arc motion primitives (forward, reverse, straight,
# and steered). Costs penalize reversing, gear changes (K-turns), and abrupt
# steering transitions, while sub-stepped arc checks prevent corner-cutting
# through thin walls or garage door jambs.

# ---------------------------------------------------------------------------
# Planning status codes, control primitive, and result type
# ---------------------------------------------------------------------------

const SUCCESS = :success
const NO_PATH_FOUND = :no_path_found
const START_IN_COLLISION = :start_in_collision
const GOAL_IN_COLLISION = :goal_in_collision

"""
    PlanStatus

Status code for a planning result (`SUCCESS`, `NO_PATH_FOUND`,
`START_IN_COLLISION`, or `GOAL_IN_COLLISION`).
"""
const PlanStatus = Symbol

"""
    Control(v, δ, dt)

A single constant-control bicycle-model motion primitive:
- `v`: signed longitudinal velocity (m/s; `> 0` forward, `< 0` reverse)
- `δ`: front-wheel steering angle (radians; `> 0` left, `< 0` right)
- `dt`: duration of the segment (s)
"""
struct Control
    v::Float64
    δ::Float64
    dt::Float64
end

"""
    PlanResult

Planning result returned by [`plan_park`](@ref), [`plan_leave`](@ref), and
[`plan_park_via_leave`](@ref).
- `status`: one of `SUCCESS`, `NO_PATH_FOUND`, `START_IN_COLLISION`, `GOAL_IN_COLLISION`
- `path`: rear-axle-center poses from start to goal (empty on failure)
- `reason`: human-readable failure reason (empty on success)
- `env_used`: the (clearance-inflated) environment used during planning
- `expanded`: number of search nodes expanded
- `controls`: sequence of [`Control`](@ref) primitives connecting consecutive poses
  in `path` (`length(controls) == max(length(path) - 1, 0)`)
"""
struct PlanResult
    status::PlanStatus
    path::Vector{Pose}
    reason::String
    env_used::Environment
    expanded::Int
    controls::Vector{Control}
end

# Backward-compatible 5-argument constructor
function PlanResult(
        status::PlanStatus, path::Vector{Pose}, reason::String,
        env_used::Environment, expanded::Int
    )
    return PlanResult(status, path, reason, env_used, expanded, Control[])
end

# ---------------------------------------------------------------------------
# Typed binary min-heap priority queue (min-heap on f = g + h)
# ---------------------------------------------------------------------------

mutable struct MinHeap{V}
    keys::Vector{Float64}
    vals::Vector{V}
end
MinHeap{V}() where {V} = MinHeap{V}(Float64[], V[])
MinHeap() = MinHeap{Any}(Float64[], Any[])

@inline function _heap_swap!(h::MinHeap, i::Int, j::Int)
    h.keys[i], h.keys[j] = h.keys[j], h.keys[i]
    return h.vals[i], h.vals[j] = h.vals[j], h.vals[i]
end

function _heap_up!(h::MinHeap, i::Int)
    while i > 1
        p = i >>> 1
        if h.keys[i] < h.keys[p]
            _heap_swap!(h, i, p)
            i = p
        else
            break
        end
    end
    return
end

function _heap_down!(h::MinHeap, i::Int)
    n = length(h.keys)
    while true
        l = i << 1
        r = l + 1
        smallest = i
        if l <= n && h.keys[l] < h.keys[smallest]
            smallest = l
        end
        if r <= n && h.keys[r] < h.keys[smallest]
            smallest = r
        end
        if smallest != i
            _heap_swap!(h, i, smallest)
            i = smallest
        else
            break
        end
    end
    return
end

function heappush!(h::MinHeap{V}, key::Float64, val::V) where {V}
    push!(h.keys, key)
    push!(h.vals, val)
    return _heap_up!(h, length(h.keys))
end

function heappop!(h::MinHeap{V}) where {V}
    n = length(h.keys)
    n == 0 && error("pop from empty heap")
    top_key = h.keys[1]
    top_val = h.vals[1]
    h.keys[1] = h.keys[n]
    h.vals[1] = h.vals[n]
    pop!(h.keys)
    pop!(h.vals)
    if n > 1
        _heap_down!(h, 1)
    end
    return top_key, top_val
end

# ---------------------------------------------------------------------------
# Discrete grid over (x, y, θ)
# ---------------------------------------------------------------------------

"""
    grid_key(pose, dx, dy, dθ) -> Tuple{Int,Int,Int}

Quantize a continuous pose into discrete grid indices `(ix, iy, ith)`, wrapping
`ith` cleanly modulo `round(Int, 2π / dθ)` so `0` and `2π` share the same bin.
"""
@inline function grid_key(
        pose::Pose, dx::Float64, dy::Float64, dθ::Float64,
        θmax::Int = max(1, round(Int, 2π / dθ))
    )
    ix = round(Int, pose.x / dx)
    iy = round(Int, pose.y / dy)
    ith = mod(round(Int, mod2pi(pose.θ) / dθ), θmax)
    return (ix, iy, ith)
end

"""
    GridSpec(dx, dy, dθ; xmin, xmax, ymin, ymax)

Define the discrete search grid resolution and spatial bounds.
"""
struct GridSpec
    dx::Float64
    dy::Float64
    dθ::Float64
    xmin::Float64
    xmax::Float64
    ymin::Float64
    ymax::Float64
    θmax::Int
end

function GridSpec(
        dx::Real, dy::Real, dθ::Real;
        xmin::Real, xmax::Real, ymin::Real, ymax::Real
    )
    θmax = max(1, round(Int, 2π / Float64(dθ)))
    return GridSpec(
        Float64(dx), Float64(dy), Float64(dθ),
        Float64(xmin), Float64(xmax), Float64(ymin), Float64(ymax),
        θmax
    )
end

@inline function in_grid(g::GridSpec, pose::Pose)
    return g.xmin <= pose.x <= g.xmax &&
        g.ymin <= pose.y <= g.ymax
end

# ---------------------------------------------------------------------------
# Kinematic integration (bicycle model, rear-axle reference point)
# ---------------------------------------------------------------------------

@inline function _angle_diff(a::Float64, b::Float64)
    return mod2pi(a - b + π) - π
end

"""
    step_vehicle(vehicle, pose, v, δ, dt) -> Pose

Integrate the bicycle model for a single step.
- `v`: velocity (m/s, signed: positive = forward, negative = reverse)
- `δ`: front-wheel steering angle (radians, positive = left turn)
- `dt`: time step (s)

Returns the new rear-axle-center pose. When `|δ| < 1e-6`, falls back to
straight-line motion to avoid division by zero.
"""
@inline function step_vehicle(vehicle::Vehicle, pose::Pose, v::Real, δ::Real, dt::Real)
    vf = Float64(v)
    δf = Float64(δ)
    dtf = Float64(dt)
    if abs(δf) < 1.0e-6
        return Pose(
            pose.x + vf * cos(pose.θ) * dtf,
            pose.y + vf * sin(pose.θ) * dtf,
            pose.θ
        )
    end
    L = vehicle.wheelbase
    R = L / tan(δf)                      # turning radius
    dθ = vf * dtf / R                    # heading change
    cx = pose.x - R * sin(pose.θ)        # center of the turning circle
    cy = pose.y + R * cos(pose.θ)
    θn = pose.θ + dθ
    xn = cx + R * sin(θn)
    yn = cy - R * cos(θn)
    return Pose(xn, yn, θn)
end

step_vehicle(vehicle::Vehicle, pose::Pose, ctrl::Control) =
    step_vehicle(vehicle, pose, ctrl.v, ctrl.δ, ctrl.dt)

"""
    segment_clear(vehicle, pose, v, δ, dt, env; max_substep=0.25) -> Bool

Verify that the entire circular-arc motion primitive `(v, δ, dt)` starting from
`pose` remains collision-free in `env` by sub-stepping at intervals of at most
`max_substep` meters. Prevents the vehicle from cutting corners or tunneling
through thin garage walls and door jambs.
"""
function segment_clear(
        vehicle::Vehicle, pose::Pose, v::Float64, δ::Float64,
        dt::Float64, env::Environment; max_substep::Float64 = 0.25
    )
    arc_len = abs(v) * dt
    n = max(1, ceil(Int, arc_len / max_substep))
    sub_dt = dt / n
    cur = pose
    for _ in 1:n
        cur = step_vehicle(vehicle, cur, v, δ, sub_dt)
        if is_collision(vehicle, cur, env)
            return false
        end
    end
    return true
end

# ---------------------------------------------------------------------------
# Action set (forward/reverse + straight + sampled steering angles)
# ---------------------------------------------------------------------------

"""
    action_set(max_steer; v=2.0, dt=0.5, n_steer=5, include_straight=true)

Build the discrete action set of `(v, δ, dt)` motion primitives. Samples
`n_steer` non-zero steering angles in `(0, max_steer]` and their negatives, plus
straight-line motion (`δ = 0.0`) when `include_straight=true`, in both forward
and reverse directions.
"""
function action_set(
        max_steer::Real; v::Real = 2.0, dt::Real = 0.5,
        n_steer::Int = 5, include_straight::Bool = true
    )
    vf = Float64(v)
    dtf = Float64(dt)
    actions = Vector{Tuple{Float64, Float64, Float64}}()
    if include_straight
        push!(actions, (vf, 0.0, dtf))
        push!(actions, (-vf, 0.0, dtf))
    end
    if n_steer > 0
        steers = LinRange(0.0, Float64(max_steer), n_steer + 1)[2:end]
        for s in steers
            for dir in (1.0, -1.0)
                push!(actions, (dir * vf, s, dtf))
                push!(actions, (dir * vf, -s, dtf))
            end
        end
    end
    return actions
end

# ---------------------------------------------------------------------------
# Heuristics and goal tests
# ---------------------------------------------------------------------------

@inline function _dist(a::Pose, b::Pose)
    return hypot(a.x - b.x, a.y - b.y)
end

@inline function heuristic(pose::Pose, goal::Pose)
    return _dist(pose, goal)
end

@inline function _pose_near(
        a::Pose, b::Pose, pos_tol::Float64, θ_tol::Float64;
        allow_flipped::Bool = false
    )
    if _dist(a, b) > pos_tol
        return false
    end
    dθ = abs(_angle_diff(a.θ, b.θ))
    if dθ <= θ_tol
        return true
    end
    if allow_flipped && abs(dθ - π) <= θ_tol
        return true
    end
    return false
end

# ---------------------------------------------------------------------------
# Core Hybrid-A* search
# ---------------------------------------------------------------------------

const StateKey = NTuple{4, Int}   # (ix, iy, ith, gear_dir ∈ {-1, 0, 1})

"""
    search!(vehicle, env, start, goal, grid, actions; kwargs...)

Hybrid-A* search for a collision-free path from `start` to `goal` (or a custom
`goal_fn`). Returns `(ok::Bool, payload, expanded::Int, controls::Vector{Control})`.

Keyword arguments:
- `max_expand=200000`: maximum search node expansions
- `pos_tol=max(grid.dx, grid.dy)`: position tolerance to accept goal (m)
- `θ_tol=max(grid.dθ, deg2rad(12))`: heading tolerance to accept goal (rad)
- `allow_flipped=false`: also accept `goal.θ + π` (either nose-in or back-in)
- `reverse_penalty=1.2`: cost multiplier on reverse arc length (`>= 1.0`)
- `gear_change_penalty=2.0`: extra cost (m-equivalent) per forward↔reverse switch
- `steer_change_penalty=0.2`: extra cost per radian of steering angle change
- `heuristic_weight=1.0`: A* heuristic inflation (`1.0` = admissible optimal)
- `substep=0.25`: max arc substep length for continuous collision checking (m)
- `goal_fn=nothing`: optional custom goal predicate `pose -> Bool`
- `heuristic_fn=nothing`: optional custom heuristic `pose -> Float64`
"""
function search!(
        vehicle::Vehicle, env::Environment, start::Pose,
        goal::Union{Pose, Nothing}, grid::GridSpec, actions;
        max_expand::Int = 200000,
        pos_tol::Float64 = max(grid.dx, grid.dy),
        θ_tol::Float64 = max(grid.dθ, deg2rad(12)),
        allow_flipped::Bool = false,
        reverse_penalty::Float64 = 1.2,
        gear_change_penalty::Float64 = 2.0,
        steer_change_penalty::Float64 = 0.2,
        clearance_weight::Float64 = 0.0,
        heuristic_weight::Float64 = 1.0,
        substep::Float64 = 0.25,
        goal_fn = nothing,
        heuristic_fn = nothing
    )
    if is_collision(vehicle, start, env)
        return (false, :start_in_collision, 0, Control[])
    end
    if goal !== nothing && goal_fn === nothing
        if is_collision(vehicle, goal, env)
            return (false, :goal_in_collision, 0, Control[])
        end
    end

    ix0, iy0, ith0 = grid_key(start, grid.dx, grid.dy, grid.dθ, grid.θmax)
    start_key::StateKey = (ix0, iy0, ith0, 0)

    h_fn(p::Pose) = if heuristic_fn !== nothing
        Float64(heuristic_fn(p))
    elseif goal !== nothing
        heuristic(p, goal)
    else
        0.0
    end

    is_goal(p::Pose) = if goal_fn !== nothing
        Bool(goal_fn(p))
    elseif goal !== nothing
        _pose_near(p, goal, pos_tol, θ_tol; allow_flipped = allow_flipped)
    else
        false
    end

    # Check if already at goal
    if is_goal(start)
        return (true, Pose[start], 1, Control[])
    end

    open = MinHeap{StateKey}()
    g_score = Dict{StateKey, Float64}()
    parent = Dict{StateKey, StateKey}()
    pose_of = Dict{StateKey, Pose}()
    ctrl_of = Dict{StateKey, Control}()
    closed = Set{StateKey}()

    sizehint!(g_score, 4096)
    sizehint!(pose_of, 4096)
    sizehint!(closed, 4096)

    g_score[start_key] = 0.0
    pose_of[start_key] = start
    heappush!(open, heuristic_weight * h_fn(start), start_key)

    expanded = 0
    while !isempty(open.keys)
        _, current = heappop!(open)
        current in closed && continue
        push!(closed, current)

        expanded += 1
        if expanded > max_expand
            return (false, :no_path_found, expanded, Control[])
        end

        curr_pose = pose_of[current]
        if is_goal(curr_pose)
            path = Vector{Pose}()
            ctrls = Vector{Control}()
            node = current
            while haskey(parent, node)
                pushfirst!(path, pose_of[node])
                pushfirst!(ctrls, ctrl_of[node])
                node = parent[node]
            end
            pushfirst!(path, start)
            return (true, path, expanded, ctrls)
        end

        g_curr = g_score[current]
        prev_dir = current[4]
        prev_steer = prev_dir == 0 ? 0.0 : ctrl_of[current].δ

        for (v, δ, dt) in actions
            next = step_vehicle(vehicle, curr_pose, v, δ, dt)
            in_grid(grid, next) || continue
            segment_clear(vehicle, curr_pose, v, δ, dt, env; max_substep = substep) || continue

            dir = v >= 0.0 ? 1 : -1
            ixn, iyn, ithn = grid_key(next, grid.dx, grid.dy, grid.dθ, grid.θmax)
            nk::StateKey = (ixn, iyn, ithn, dir)
            nk in closed && continue

            step_len = abs(v) * dt
            move_cost = dir < 0 ? step_len * reverse_penalty : step_len
            switch_cost = (prev_dir != 0 && prev_dir != dir) ? gear_change_penalty : 0.0
            steer_cost = prev_dir == 0 ? 0.0 : steer_change_penalty * abs(δ - prev_steer)
            clr_cost = if clearance_weight > 0.0
                clearance_weight * step_len / (max(min_clearance(vehicle, next, env), 0.0) + 0.15)
            else
                0.0
            end
            tentative = g_curr + move_cost + switch_cost + steer_cost + clr_cost

            old_g = get(g_score, nk, Inf)
            if tentative < old_g
                parent[nk] = current
                pose_of[nk] = next
                ctrl_of[nk] = Control(v, δ, dt)
                g_score[nk] = tentative
                heappush!(open, tentative + heuristic_weight * h_fn(next), nk)
            end
        end
    end
    return (false, :no_path_found, expanded, Control[])
end

# ---------------------------------------------------------------------------
# Path & maneuver reversal (kinematic reversibility)
# ---------------------------------------------------------------------------

"""
    reverse_path(path::Vector{Pose}) -> Vector{Pose}

Return the poses in reverse order. Because the bicycle kinematic model is
time-reversible, a collision-free exit path traversed in reverse is also a
kinematically valid, collision-free entry path.
"""
reverse_path(path::Vector{Pose}) = reverse(path)

"""
    reverse_controls(controls::Vector{Control}) -> Vector{Control}

Time-reverse a sequence of bicycle-model controls: reverse their order and negate
every velocity (`v -> -v`) while keeping each steering angle `δ` and step `dt`
unchanged.
"""
function reverse_controls(controls::Vector{Control})
    return Control[Control(-c.v, c.δ, c.dt) for c in Iterators.reverse(controls)]
end

"""
    reverse_maneuver(res::PlanResult) -> PlanResult

Time-reverse a planned maneuver (e.g., convert an easy garage exit plan into an
exact parking-entry plan).
"""
function reverse_maneuver(res::PlanResult)
    return PlanResult(
        res.status,
        reverse_path(res.path),
        res.reason,
        res.env_used,
        res.expanded,
        reverse_controls(res.controls)
    )
end

# ---------------------------------------------------------------------------
# Top-level planners
# ---------------------------------------------------------------------------

function _spot_goal_pose(vehicle::Vehicle, spot::ParkingSpot, orientation::Symbol)
    c = spot.center
    θ = if orientation == :spot
        c.θ
    elseif orientation == :reverse
        mod2pi(c.θ + π)
    elseif orientation == :either
        c.θ
    else
        throw(ArgumentError("orientation must be :spot, :reverse, or :either (got :$orientation)"))
    end
    return rear_axle_pose(vehicle, c.x, c.y, θ)
end

function _build_plan_result(
        ok::Bool, res, expanded::Int, controls::Vector{Control},
        env_p::Environment, goal_label::String
    )
    if ok
        return PlanResult(SUCCESS, res::Vector{Pose}, "", env_p, expanded, controls)
    elseif res == :start_in_collision
        return PlanResult(
            START_IN_COLLISION, Pose[],
            "start pose is in collision (not in a valid free space)",
            env_p, expanded, Control[]
        )
    elseif res == :goal_in_collision
        return PlanResult(
            GOAL_IN_COLLISION, Pose[],
            "$goal_label is in collision (spot may be blocked)",
            env_p, expanded, Control[]
        )
    else
        return PlanResult(
            NO_PATH_FOUND, Pose[],
            "no path found within the expansion limit (try loosening grid/action resolution or raising max_expand)",
            env_p, expanded, Control[]
        )
    end
end

"""
    plan_park(vehicle, env, start; clearance=0.15,
              dx=0.3, dy=0.3, dθ=deg2rad(15),
              v=2.0, dt=0.5, n_steer=5, max_expand=200000,
              orientation=:spot,
              reverse_penalty=1.2, gear_change_penalty=2.0,
              steer_change_penalty=0.2, heuristic_weight=1.0,
              pos_tol=max(dx, dy), θ_tol=max(dθ, deg2rad(12)),
              substep=0.25) -> PlanResult

Plan a collision-free path for parking `vehicle` into `env.spot`, starting from
`start` (given in geometric-center coordinates and converted to the rear-axle
reference internally).

`orientation` controls the final heading inside `env.spot`:
- `:spot` (default): align with `env.spot.center.θ`
- `:reverse`: park facing the opposite direction (`env.spot.center.θ + π`), e.g.
  backing into a nose-in garage spot
- `:either`: accept whichever orientation yields the lower-cost maneuver
"""
function plan_park(
        vehicle::Vehicle, env::Environment, start::Pose;
        clearance::Float64 = 0.15,
        dx::Float64 = 0.3, dy::Float64 = 0.3, dθ::Float64 = deg2rad(15),
        v::Float64 = 2.0, dt::Float64 = 0.5, n_steer::Int = 5,
        max_expand::Int = 200000,
        orientation::Symbol = :spot,
        reverse_penalty::Float64 = 1.2,
        gear_change_penalty::Float64 = 2.0,
        steer_change_penalty::Float64 = 0.2,
        clearance_weight::Float64 = 0.0,
        heuristic_weight::Float64 = 1.0,
        pos_tol::Float64 = max(dx, dy),
        θ_tol::Float64 = max(dθ, deg2rad(12)),
        substep::Float64 = 0.25
    )
    env_p = with_clearance(env, clearance)
    b = env_p.bounds
    grid = GridSpec(
        dx, dy, dθ;
        xmin = b.cx - b.L / 2, xmax = b.cx + b.L / 2,
        ymin = b.cy - b.W / 2, ymax = b.cy + b.W / 2
    )
    actions = action_set(vehicle.max_steer; v = v, dt = dt, n_steer = n_steer)

    start_r = rear_axle_pose(vehicle, start.x, start.y, start.θ)

    if orientation == :either
        goal_fwd = _spot_goal_pose(vehicle, env_p.spot, :spot)
        goal_rev = _spot_goal_pose(vehicle, env_p.spot, :reverse)
        # Note: because the rear axle is offset from the geometric center,
        # goal_fwd and goal_rev have slightly different rear-axle (x, y) coords!
        # Accept arriving at either rear-axle goal pose.
        fwd_ok = !is_collision(vehicle, goal_fwd, env_p)
        rev_ok = !is_collision(vehicle, goal_rev, env_p)
        if !fwd_ok && !rev_ok
            return _build_plan_result(
                false, :goal_in_collision, 0, Control[],
                env_p, "parking spot goal"
            )
        end
        gfn = p -> (fwd_ok && _pose_near(p, goal_fwd, pos_tol, θ_tol)) ||
            (rev_ok && _pose_near(p, goal_rev, pos_tol, θ_tol))
        hfn = p -> min(
            fwd_ok ? _dist(p, goal_fwd) : Inf,
            rev_ok ? _dist(p, goal_rev) : Inf
        )
        ok, res, expanded, ctrls = search!(
            vehicle, env_p, start_r, nothing, grid, actions;
            max_expand = max_expand,
            reverse_penalty = reverse_penalty,
            gear_change_penalty = gear_change_penalty,
            steer_change_penalty = steer_change_penalty,
            clearance_weight = clearance_weight,
            heuristic_weight = heuristic_weight,
            substep = substep,
            goal_fn = gfn,
            heuristic_fn = hfn
        )
        return _build_plan_result(ok, res, expanded, ctrls, env_p, "parking spot goal")
    else
        goal = _spot_goal_pose(vehicle, env_p.spot, orientation)
        ok, res, expanded, ctrls = search!(
            vehicle, env_p, start_r, goal, grid, actions;
            max_expand = max_expand,
            pos_tol = pos_tol,
            θ_tol = θ_tol,
            reverse_penalty = reverse_penalty,
            gear_change_penalty = gear_change_penalty,
            steer_change_penalty = steer_change_penalty,
            clearance_weight = clearance_weight,
            heuristic_weight = heuristic_weight,
            substep = substep
        )
        return _build_plan_result(ok, res, expanded, ctrls, env_p, "parking spot goal")
    end
end

"""
    plan_leave(vehicle, env, start; goal=nothing, exit_region=nothing,
               exit_heuristic=nothing, clearance=0.15,
               dx=0.3, dy=0.3, dθ=deg2rad(15),
               v=2.0, dt=0.5, n_steer=5, max_expand=200000,
               reverse_penalty=1.2, gear_change_penalty=2.0,
               steer_change_penalty=0.2, heuristic_weight=1.0,
               pos_tol=max(dx, dy), θ_tol=max(dθ, deg2rad(12)),
               substep=0.25) -> PlanResult

Plan a collision-free path for `vehicle` to leave the parking spot starting from
`start` (geometric-center pose, e.g. `env.spot.center`).

Target specification (in priority order):
1. If `exit_region` is provided (a predicate `rear_axle_pose -> Bool`), the search
   terminates as soon as the vehicle enters that open exit zone — modeling the
   real-world asymmetry where leaving only requires reaching *any* comfortable pose
   on the driveway/street.
2. If `goal::Pose` is provided (in geometric-center coordinates), the planner drives
   to that exact exit pose on the street/aisle.
3. If both are `nothing`, defaults to pulling `2.5 * vehicle.Lf` ahead along
   `start.θ`.
"""
function plan_leave(
        vehicle::Vehicle, env::Environment, start::Pose;
        goal::Union{Pose, Nothing} = nothing,
        exit_region = nothing,
        exit_heuristic = nothing,
        clearance::Float64 = 0.15,
        dx::Float64 = 0.3, dy::Float64 = 0.3, dθ::Float64 = deg2rad(15),
        v::Float64 = 2.0, dt::Float64 = 0.5, n_steer::Int = 5,
        max_expand::Int = 200000,
        reverse_penalty::Float64 = 1.2,
        gear_change_penalty::Float64 = 2.0,
        steer_change_penalty::Float64 = 0.2,
        clearance_weight::Float64 = 0.0,
        heuristic_weight::Float64 = 1.0,
        pos_tol::Float64 = max(dx, dy),
        θ_tol::Float64 = max(dθ, deg2rad(12)),
        substep::Float64 = 0.25
    )
    env_p = with_clearance(env, clearance)
    b = env_p.bounds
    grid = GridSpec(
        dx, dy, dθ;
        xmin = b.cx - b.L / 2, xmax = b.cx + b.L / 2,
        ymin = b.cy - b.W / 2, ymax = b.cy + b.W / 2
    )
    actions = action_set(vehicle.max_steer; v = v, dt = dt, n_steer = n_steer)

    start_r = rear_axle_pose(vehicle, start.x, start.y, start.θ)

    if exit_region !== nothing
        ok, res, expanded, ctrls = search!(
            vehicle, env_p, start_r, nothing, grid, actions;
            max_expand = max_expand,
            reverse_penalty = reverse_penalty,
            gear_change_penalty = gear_change_penalty,
            steer_change_penalty = steer_change_penalty,
            clearance_weight = clearance_weight,
            heuristic_weight = heuristic_weight,
            substep = substep,
            goal_fn = exit_region,
            heuristic_fn = exit_heuristic
        )
        return _build_plan_result(ok, res, expanded, ctrls, env_p, "exit region")
    end

    goal_r = if goal !== nothing
        rear_axle_pose(vehicle, goal.x, goal.y, goal.θ)
    else
        Pose(
            start_r.x + 2.5 * vehicle.Lf * cos(start_r.θ),
            start_r.y + 2.5 * vehicle.Lf * sin(start_r.θ),
            start_r.θ
        )
    end

    ok, res, expanded, ctrls = search!(
        vehicle, env_p, start_r, goal_r, grid, actions;
        max_expand = max_expand,
        pos_tol = pos_tol,
        θ_tol = θ_tol,
        reverse_penalty = reverse_penalty,
        gear_change_penalty = gear_change_penalty,
        steer_change_penalty = steer_change_penalty,
        clearance_weight = clearance_weight,
        heuristic_weight = heuristic_weight,
        substep = substep
    )
    return _build_plan_result(ok, res, expanded, ctrls, env_p, "pull-out goal")
end

"""
    plan_park_via_leave(vehicle, env, start; orientation=:spot, kwargs...) -> PlanResult

Plan a parking maneuver by **solving the easier exit problem first** (starting
inside the tight parking spot and expanding out into the open street/aisle toward
`start`), then time-reversing the resulting trajectory and controls via
[`reverse_maneuver`](@ref).

Because expanding out of a narrow garage doorway into open space avoids the
dead-ends that trap forward search into a tight doorway, this often expands far
fewer nodes than [`plan_park`](@ref) and directly demonstrates kinematic
reversibility vs. search asymmetry.
"""
function plan_park_via_leave(
        vehicle::Vehicle, env::Environment, start::Pose;
        orientation::Symbol = :spot,
        kwargs...
    )
    c = env.spot.center
    spot_pose = if orientation == :spot
        c
    elseif orientation == :reverse
        Pose(c.x, c.y, mod2pi(c.θ + π))
    else
        throw(ArgumentError("plan_park_via_leave supports orientation = :spot or :reverse"))
    end
    leave_res = plan_leave(vehicle, env, spot_pose; goal = start, kwargs...)
    if leave_res.status != SUCCESS
        # Map start/goal collision labels back to parking perspective
        status = if leave_res.status == START_IN_COLLISION
            GOAL_IN_COLLISION
        elseif leave_res.status == GOAL_IN_COLLISION
            START_IN_COLLISION
        else
            leave_res.status
        end
        return PlanResult(
            status, Pose[], leave_res.reason,
            leave_res.env_used, leave_res.expanded, Control[]
        )
    end
    return reverse_maneuver(leave_res)
end

# ---------------------------------------------------------------------------
# Path refinement (kinematically exact arc subdivision, collision-verified)
# ---------------------------------------------------------------------------

# Recover an approximate constant-control circular arc (v, δ, dt) connecting
# two rear-axle poses `a` and `b` over duration `dt`.
function _infer_control(vehicle::Vehicle, a::Pose, b::Pose, dt::Float64)
    dx = b.x - a.x
    dy = b.y - a.y
    chord = hypot(dx, dy)
    if chord < 1.0e-9
        return Control(0.0, 0.0, dt)
    end
    # Signed motion direction along heading of `a`
    forward_proj = dx * cos(a.θ) + dy * sin(a.θ)
    dir = forward_proj >= 0.0 ? 1.0 : -1.0
    dθ = _angle_diff(b.θ, a.θ)
    if abs(dθ) < 1.0e-5
        return Control(dir * chord / dt, 0.0, dt)
    end
    # Arc length from chord: chord = 2 * |R| * sin(|dθ|/2)
    sin_half = sin(abs(dθ) / 2)
    arc_len = abs(sin_half) > 1.0e-6 ? chord * (abs(dθ) / (2 * sin_half)) : chord
    v = dir * arc_len / dt
    # R = v * dt / dθ = L / tan(δ) => tan(δ) = L * dθ / (v * dt)
    δ = clamp(
        atan(vehicle.wheelbase * dθ, v * dt),
        -vehicle.max_steer, vehicle.max_steer
    )
    return Control(v, δ, dt)
end

"""
    refine_path(vehicle, env, path; n_interp=4, dt=0.5, kwargs...) -> Vector{Pose}
    refine_path(vehicle, env, res::PlanResult; n_interp=4) -> Vector{Pose}

Subdivide a planned discrete path into a denser, kinematically smooth,
collision-free trajectory along the exact bicycle-model circular arcs.

When passed a [`PlanResult`](@ref) with recorded `controls`, each primitive arc
is subdivided directly with `step_vehicle`. When passed a bare `Vector{Pose}`,
the circular arc connecting each consecutive pair is inferred and subdivided,
with collision verification against `env`.
"""
function refine_path(
        vehicle::Vehicle, env::Environment, res::PlanResult;
        n_interp::Int = 4
    )
    isempty(res.path) && return Pose[]
    if length(res.controls) == length(res.path) - 1
        out = Vector{Pose}()
        sizehint!(out, length(res.controls) * n_interp + 1)
        push!(out, res.path[1])
        for (i, ctrl) in enumerate(res.controls)
            sub_dt = ctrl.dt / n_interp
            cur = res.path[i]
            for k in 1:n_interp
                cur = step_vehicle(vehicle, cur, ctrl.v, ctrl.δ, sub_dt)
                if k == n_interp
                    push!(out, res.path[i + 1])
                elseif !is_collision(vehicle, cur, env)
                    push!(out, cur)
                end
            end
        end
        return out
    end
    return refine_path(vehicle, env, res.path; n_interp = n_interp)
end

function refine_path(
        vehicle::Vehicle, env::Environment, path::Vector{Pose};
        n_interp::Int = 4, v::Float64 = 2.0, dt::Float64 = 0.5,
        n_steer::Int = 5, n_inner::Int = 2, n_tries::Int = 8
    )
    isempty(path) && return Pose[]
    length(path) == 1 && return copy(path)

    out = Vector{Pose}()
    sizehint!(out, (length(path) - 1) * n_interp + 1)
    push!(out, path[1])

    for i in 1:(length(path) - 1)
        a = path[i]
        b = path[i + 1]
        ctrl = _infer_control(vehicle, a, b, dt)
        sub_dt = dt / n_interp
        # First check if the inferred arc lands close to b and stays clear
        arc_pts = Vector{Pose}(undef, n_interp - 1)
        cur = a
        arc_ok = true
        for k in 1:(n_interp - 1)
            cur = step_vehicle(vehicle, cur, ctrl.v, ctrl.δ, sub_dt)
            if is_collision(vehicle, cur, env)
                arc_ok = false
                break
            end
            arc_pts[k] = cur
        end
        if arc_ok
            end_check = step_vehicle(vehicle, cur, ctrl.v, ctrl.δ, sub_dt)
            arc_ok = _dist(end_check, b) < 0.25 * max(_dist(a, b), 0.5)
        end

        if arc_ok
            append!(out, arc_pts)
        else
            # Safe collision-checked linear fallback
            dθ = _angle_diff(b.θ, a.θ)
            for k in 1:(n_interp - 1)
                t = k / n_interp
                cand = Pose(
                    a.x + (b.x - a.x) * t,
                    a.y + (b.y - a.y) * t,
                    a.θ + dθ * t
                )
                if !is_collision(vehicle, cand, env)
                    push!(out, cand)
                end
            end
        end
        push!(out, b)
    end
    return out
end
