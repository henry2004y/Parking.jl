# Vehicle dynamics model
#
# Convention: the reference point is the rear-axle center. The vehicle's local
# frame has its x-axis pointing forward and its y-axis pointing to the left.
# With this choice the rear-axle center follows circular arcs under the bicycle
# model, which makes kinematic integration and footprint/collision computation easy.

"""
    Pose(x, y, θ)

The vehicle configuration (pose) in the environment.
- `x`, `y`: rear-axle center coordinates (meters)
- `θ`: heading angle (radians, 0 means aligned with the +x direction)
"""
struct Pose
    x::Float64
    y::Float64
    θ::Float64
end

"""
    Vehicle(Lf, Lr, width, wheelbase, max_steer)

Vehicle geometry and constraints.
- `Lf`: distance from rear axle to front bumper (m)
- `Lr`: distance from rear axle to rear bumper (m)
- `width`: vehicle width (m)
- `wheelbase`: distance between front and rear axles (m)
- `max_steer`: maximum front-wheel steering angle (radians)
"""
struct Vehicle
    Lf::Float64
    Lr::Float64
    width::Float64
    wheelbase::Float64
    max_steer::Float64
end

"""
    Vehicle(length, width, wheelbase; max_steer=deg2rad(40))

Construct a vehicle from overall length, width, and wheelbase. The axles are
centered symmetrically along the body by default (so front and rear overhangs
are both `(length - wheelbase) / 2`).
"""
function Vehicle(
        length::Real, width::Real, wheelbase::Real;
        max_steer::Real = deg2rad(40)
    )
    front_overhang = (length - wheelbase) / 2     # front axle to front bumper
    Lf = front_overhang + wheelbase               # rear axle to front bumper
    Lr = length - Lf                              # rear axle to rear bumper
    return Vehicle(
        Float64(Lf), Float64(Lr), Float64(width),
        Float64(wheelbase), Float64(max_steer)
    )
end

"""
    vehicle_length(vehicle) -> Float64

Return the overall bumper-to-bumper length (`Lf + Lr`) of `vehicle` in meters.
"""
vehicle_length(v::Vehicle) = v.Lf + v.Lr

"""
    min_turning_radius(vehicle) -> Float64

Return the minimum turning radius of the rear-axle center (`wheelbase / tan(max_steer)`),
in meters.
"""
min_turning_radius(v::Vehicle) = v.wheelbase / tan(v.max_steer)

"""
    outer_turning_radius(vehicle) -> Float64

Return the minimum wall-to-wall turning radius swept by the outer front bumper corner:
`hypot(min_turning_radius(v) + width / 2, Lf)`. This determines how far the front
overhang swings out when turning into or out of a tight garage door.
"""
function outer_turning_radius(v::Vehicle)
    R = min_turning_radius(v)
    return hypot(R + v.width / 2, v.Lf)
end

"""
    compact_car() -> Vehicle

A typical compact hatchback (4.1 m × 1.75 m, wheelbase 2.55 m, max steer 38°).
"""
compact_car() = Vehicle(4.1, 1.75, 2.55; max_steer = deg2rad(38))

"""
    sedan() -> Vehicle

A typical mid-size sedan (4.6 m × 1.85 m, wheelbase 2.75 m, max steer 36°).
"""
sedan() = Vehicle(4.6, 1.85, 2.75; max_steer = deg2rad(36))

"""
    suv() -> Vehicle

A typical mid-size SUV (4.9 m × 1.98 m, wheelbase 2.85 m, max steer 35°).
"""
suv() = Vehicle(4.9, 1.98, 2.85; max_steer = deg2rad(35))

"""
    pickup_truck() -> Vehicle

A full-size crew-cab pickup truck (5.6 m × 2.05 m, wheelbase 3.45 m, max steer 33°).
"""
pickup_truck() = Vehicle(5.6, 2.05, 3.45; max_steer = deg2rad(33))

"""
    rear_axle_pose(vehicle, x, y, θ) -> Pose
    rear_axle_pose(vehicle, p::Pose) -> Pose

Convert a geometric-center pose into the internally used rear-axle-center pose.
The geometric center sits forward of the rear axle by `(Lf - Lr) / 2` along the
heading `θ`.
"""
function rear_axle_pose(vehicle::Vehicle, x::Real, y::Real, θ::Real)
    shift = (vehicle.Lf - vehicle.Lr) / 2
    return Pose(Float64(x) - shift * cos(θ), Float64(y) - shift * sin(θ), Float64(θ))
end
rear_axle_pose(vehicle::Vehicle, p::Pose) = rear_axle_pose(vehicle, p.x, p.y, p.θ)

"""
    center_pose(vehicle, rear_pose::Pose) -> Pose

Convert a rear-axle-center pose back into the vehicle's geometric-center pose.
Inverse of [`rear_axle_pose`](@ref).
"""
function center_pose(vehicle::Vehicle, p::Pose)
    shift = (vehicle.Lf - vehicle.Lr) / 2
    return Pose(p.x + shift * cos(p.θ), p.y + shift * sin(p.θ), p.θ)
end

# Allocation-free 4-corner tuple helper used on hot collision/distance paths.
@inline function _footprint_tuple(vehicle::Vehicle, pose::Pose)
    w = vehicle.width / 2
    c = cos(pose.θ)
    s = sin(pose.θ)
    lf = vehicle.Lf
    lr = -vehicle.Lr
    x = pose.x
    y = pose.y
    return (
        (x + lf * c - w * s, y + lf * s + w * c),   # 1: front-left
        (x + lf * c + w * s, y + lf * s - w * c),   # 2: front-right
        (x + lr * c + w * s, y + lr * s - w * c),   # 3: rear-right
        (x + lr * c - w * s, y + lr * s + w * c),   # 4: rear-left
    )
end

"""
    footprint(vehicle, pose) -> Vector{Tuple{Float64,Float64}}

Return the world coordinates of the vehicle's four corners (a convex quadrilateral),
in the order: front-left, front-right, rear-right, rear-left. Used for collision
detection and drawing.
"""
function footprint(vehicle::Vehicle, pose::Pose)
    t = _footprint_tuple(vehicle, pose)
    return Tuple{Float64, Float64}[t[1], t[2], t[3], t[4]]
end
