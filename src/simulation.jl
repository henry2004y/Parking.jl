# Trajectory simulation
#
# Wrap a planned path into a `Trajectory` that can be evaluated at any time, and
# provide stepwise forward/reverse simulation with the bicycle model.

"""
    Trajectory(poses, dt)

A trajectory sampled at a fixed time step.
- `poses`: list of rear-axle-center poses (the path)
- `dt`: time step between adjacent poses (s)

The total duration is `dt * max(length(poses) - 1, 0)`.
"""
struct Trajectory
    poses::Vector{Pose}
    dt::Float64
end

"""
    trajectory(path; dt=0.5) -> Trajectory
    trajectory(res::PlanResult; dt=nothing) -> Trajectory

Build a `Trajectory` from a planned path or [`PlanResult`](@ref). When given a
`PlanResult` with recorded controls, `dt` defaults to the control time step.
"""
function trajectory(path::Vector{Pose}; dt::Float64 = 0.5)
    return Trajectory(path, dt)
end

function trajectory(res::PlanResult; dt::Union{Float64, Nothing} = nothing)
    step_dt = if dt !== nothing
        dt
    elseif !isempty(res.controls)
        res.controls[1].dt
    else
        0.5
    end
    return Trajectory(res.path, step_dt)
end

"""
    duration(traj) -> Float64

Total duration of the trajectory (s).
"""
function duration(traj::Trajectory)
    isempty(traj.poses) && return 0.0
    return traj.dt * (length(traj.poses) - 1)
end

"""
    (traj::Trajectory)(t) -> Pose

Sample the trajectory at time `t` (seconds). Clamps `t` into `[0, duration(traj)]`
and returns the nearest sample pose.
"""
function (traj::Trajectory)(t::Real)
    n = length(traj.poses)
    n == 0 && error("cannot sample an empty trajectory")
    idx = clamp(round(Int, t / traj.dt) + 1, 1, n)
    return traj.poses[idx]
end

"""
    simulate(vehicle, start, controls; n_sub=1) -> Vector{Pose}

Roll out a sequence of [`Control`](@ref) inputs open-loop from `start` (rear-axle
pose) using `step_vehicle`. Each control step is subdivided into `n_sub` equal
sub-steps for smoother animation or finer collision checks.
"""
function simulate(
        vehicle::Vehicle, start::Pose,
        controls::AbstractVector{Control}; n_sub::Int = 1
    )
    n_sub >= 1 || throw(ArgumentError("n_sub must be >= 1"))
    out = Vector{Pose}(undef, length(controls) * n_sub + 1)
    out[1] = start
    cur = start
    idx = 1
    for ctrl in controls
        sub_dt = ctrl.dt / n_sub
        for _ in 1:n_sub
            cur = step_vehicle(vehicle, cur, ctrl.v, ctrl.δ, sub_dt)
            idx += 1
            out[idx] = cur
        end
    end
    return out
end

"""
    simulate(vehicle, traj; dt=traj.dt) -> Vector{Pose}

Re-simulate `traj` with the bicycle kinematic model (supporting both forward and
reverse segments), returning the actually reached poses.
"""
function simulate(vehicle::Vehicle, traj::Trajectory; dt::Float64 = traj.dt)
    isempty(traj.poses) && return Pose[]
    length(traj.poses) == 1 && return copy(traj.poses)

    out = Vector{Pose}()
    push!(out, traj.poses[1])
    t = 0.0
    T = duration(traj)
    while t < T - 1.0e-9
        i = clamp(floor(Int, t / traj.dt) + 1, 1, length(traj.poses) - 1)
        cur = out[end]
        nxt = traj.poses[i + 1]
        seg_dt = max(traj.dt - (t - (i - 1) * traj.dt), min(dt, traj.dt))
        ctrl = _infer_control(vehicle, cur, nxt, seg_dt)
        step_dt = min(dt, T - t)
        next_pose = step_vehicle(vehicle, cur, ctrl.v, ctrl.δ, step_dt)
        push!(out, next_pose)
        t += step_dt
    end
    return out
end
