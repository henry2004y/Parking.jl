# Scenario factory
#
# Pre-built scenarios for testing and study: open lot, parallel parking,
# perpendicular parking (nose-in / back-in / nose-out), angled parking,
# three-row lot, and realistic single/two-car home garages.

"""
    build_lot(; length=20.0, width=10.0) -> (Environment, Vehicle)

Build a simple open-lot scenario. The lot is an axis-aligned rectangle with no
obstacles; the vehicle is a typical sedan (length 4.5 m, width 1.8 m, wheelbase
2.7 m). Mainly for verifying basic functionality.
"""
function build_lot(; length::Float64 = 20.0, width::Float64 = 10.0)
    bounds = Rectangle(0.0, 0.0, length, width, 0.0)
    obstacles = Rectangle[]
    spot = ParkingSpot(Pose(0.0, 0.0, 0.0), 5.0, 2.4)
    env = Environment(bounds, obstacles, spot)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    parallel_parking() -> (Environment, Vehicle)

Parallel-parking scenario. The vehicle approaches along the road (the +x
direction); the parking spot is parallel to the road. Obstacles: the curb behind
the spot and the two already-parked cars in front of and behind the spot.
"""
function parallel_parking()
    spot_center = Pose(0.0, 1.6, 0.0)
    spot = ParkingSpot(spot_center, 5.0, 2.0)

    bounds = Rectangle(0.0, 0.5, 24.0, 8.0, 0.0)
    curb = Rectangle(0.0, 3.4, 24.0, 0.4, 0.0)
    front_car = Rectangle(spot_center.x + 6.0, 1.6, 4.5, 1.8, 0.0)
    rear_car = Rectangle(spot_center.x - 6.0, 1.6, 4.5, 1.8, 0.0)
    obstacles = [curb, front_car, rear_car]

    env = Environment(bounds, obstacles, spot)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    perpendicular_parking(; nose_in=true) -> (Environment, Vehicle)

Perpendicular-parking scenario. The parking spot is perpendicular to the lane.
When `nose_in=true` (default), the spot heading is `+π/2` (front first toward the
rear curb); when `nose_in=false`, the spot heading is `-π/2` (backed in, nose out).
Obstacles: the two neighboring cars on either side of the spot and the rear curb.
"""
function perpendicular_parking(; nose_in::Bool = true)
    θ = nose_in ? π / 2 : -π / 2
    spot_center = Pose(0.0, 2.0, θ)
    spot = ParkingSpot(spot_center, 5.0, 2.4)

    bounds = Rectangle(0.0, 0.0, 24.0, 10.0, 0.0)
    # Neighbor cars parked perpendicular to the lane (L=4.5 along world-y, W=1.8 along world-x)
    left_car = Rectangle(-3.5, 2.0, 4.5, 1.8, π / 2)
    right_car = Rectangle(3.5, 2.0, 4.5, 1.8, π / 2)
    curb = Rectangle(0.0, 4.8, 24.0, 0.4, 0.0)
    obstacles = [left_car, right_car, curb]

    neighbor_spots = ParkingSpot[
        ParkingSpot(Pose(-3.5, 2.0, π / 2), 5.0, 2.4),
        ParkingSpot(Pose(3.5, 2.0, π / 2), 5.0, 2.4),
    ]

    env = Environment(bounds, obstacles, spot, neighbor_spots)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    perpendicular_nose_out() -> (Environment, Vehicle)

Variant of perpendicular parking where the vehicle starts parked nose-out
(`θ = -π/2`) between two neighbor cars and a rear curb, and must pull out into
the open aisle. Used to test `plan_leave`.
"""
function perpendicular_nose_out()
    spot_center = Pose(0.0, 2.0, -π / 2)
    spot = ParkingSpot(spot_center, 5.0, 2.4)

    bounds = Rectangle(0.0, 0.0, 24.0, 28.0, 0.0)
    left_car = Rectangle(-3.5, 2.0, 4.5, 1.8, π / 2)
    right_car = Rectangle(3.5, 2.0, 4.5, 1.8, π / 2)
    curb = Rectangle(0.0, 4.8, 24.0, 0.4, 0.0)
    obstacles = [left_car, right_car, curb]

    env = Environment(bounds, obstacles, spot)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    three_rows_parking() -> (Environment, Vehicle)

Multi-spot perpendicular parking-lot row. Neighboring spots are occupied by
parked cars and a rear curb bounds the row; the vehicle starts on the lane and
parks into the open middle spot.
"""
function three_rows_parking()
    rows_y = 2.0
    spot = ParkingSpot(Pose(0.0, rows_y, π / 2), 5.0, 2.4)

    neighbor_spots = ParkingSpot[
        ParkingSpot(Pose(-3.5, rows_y, π / 2), 5.0, 2.4),
        ParkingSpot(Pose(3.5, rows_y, π / 2), 5.0, 2.4),
        ParkingSpot(Pose(-7.0, rows_y, π / 2), 5.0, 2.4),
        ParkingSpot(Pose(7.0, rows_y, π / 2), 5.0, 2.4),
    ]

    bounds = Rectangle(0.0, 0.0, 28.0, 12.0, 0.0)
    left1 = Rectangle(-3.5, rows_y, 4.5, 1.8, π / 2)
    right1 = Rectangle(3.5, rows_y, 4.5, 1.8, π / 2)
    left2 = Rectangle(-7.0, rows_y, 4.5, 1.8, π / 2)
    right2 = Rectangle(7.0, rows_y, 4.5, 1.8, π / 2)
    curb = Rectangle(0.0, 4.8, 28.0, 0.4, 0.0)
    obstacles = [left1, right1, left2, right2, curb]

    env = Environment(bounds, obstacles, spot, neighbor_spots)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    angled_parking(; angle=π/4) -> (Environment, Vehicle)

Angled (echelon) parking-lot scenario with neighboring parked cars and a rear
curb. `angle` is the spot heading relative to the `+x` driving lane (default 45°).
"""
function angled_parking(; angle::Float64 = π / 4)
    spot = ParkingSpot(Pose(0.0, 2.5, angle), 5.0, 2.4)
    dx = 3.2 / sin(angle)
    left_car = Rectangle(-dx, 2.5, 4.5, 1.8, angle)
    right_car = Rectangle(dx, 2.5, 4.5, 1.8, angle)
    curb = Rectangle(0.0, 5.8, 26.0, 0.4, 0.0)
    bounds = Rectangle(0.0, 0.0, 26.0, 12.0, 0.0)
    neighbor_spots = ParkingSpot[
        ParkingSpot(Pose(-dx, 2.5, angle), 5.0, 2.4),
        ParkingSpot(Pose(dx, 2.5, angle), 5.0, 2.4),
    ]
    env = Environment(bounds, [left_car, right_car, curb], spot, neighbor_spots)
    vehicle = Vehicle(4.5, 1.8, 2.7)
    return env, vehicle
end

"""
    garage_parking(; garage_width=3.2, garage_depth=6.0, door_width=2.55,
                     aisle_width=6.5, aisle_length=24.0, wall_thickness=0.25,
                     nose_in=true, second_car=false, center_pillar=false,
                     vehicle=sedan()) -> (Environment, Vehicle)

Build a realistic home garage opening onto a perpendicular driveway / alley:

- The garage doorway lies along `y = 0` (`y ∈ [0, wall_thickness]`), with clear
  door opening `door_width` meters centered at `x = 0`.
- The garage interior extends into `+y` (`y ∈ [wall_thickness, wall_thickness + garage_depth]`),
  enclosed by left, right, and back walls.
- The driveway / alley occupies `y ∈ [-aisle_width, 0]` and `x ∈ [-aisle_length/2, +aisle_length/2]`.
- When `second_car=true`, models a two-car garage with a second vehicle parked in
  the adjacent right bay (centered at `x = garage_width`). Set `center_pillar=true`
  to add a structural column between the two garage doors.
- `nose_in=true` sets the target spot heading to `+π/2` (front-in); `nose_in=false`
  sets `-π/2` (back-in, nose-out).

This scenario is designed to study real-world garage parking challenges: narrow
door jambs, tight alleys, front-overhang swing, nose-in vs. back-in tradeoffs,
and why exiting a garage is much more forgiving than entering it.
"""
function garage_parking(;
        garage_width::Real = 3.2,
        garage_depth::Real = 6.0,
        door_width::Real = 2.55,
        aisle_width::Real = 6.5,
        aisle_length::Real = 24.0,
        wall_thickness::Real = 0.25,
        nose_in::Bool = true,
        second_car::Bool = false,
        center_pillar::Bool = false,
        vehicle::Vehicle = sedan()
    )
    gw = Float64(garage_width)
    gd = Float64(garage_depth)
    dw = min(Float64(door_width), gw)
    aw = Float64(aisle_width)
    al = Float64(aisle_length)
    wt = Float64(wall_thickness)

    y_min = -aw
    y_max = wt + gd + wt
    x_min = -al / 2
    x_max = al / 2
    bounds = Rectangle(0.0, (y_min + y_max) / 2, al, y_max - y_min, 0.0)

    obstacles = Rectangle[]
    neighbor_spots = ParkingSpot[]

    y_interior_center = wt + gd / 2
    θ_spot = nose_in ? π / 2 : -π / 2
    spot = ParkingSpot(
        Pose(0.0, y_interior_center, θ_spot),
        min(gd - 0.4, max(vehicle_length(vehicle) + 0.5, 5.0)),
        min(dw, max(vehicle.width + 0.4, 2.4))
    )

    # Interior left & right bounds
    left_inner = -gw / 2
    right_inner = second_car ? (1.5 * gw) : (gw / 2)

    # Back wall spanning the full garage width
    back_w = (right_inner - left_inner) + 2 * wt
    push!(
        obstacles, Rectangle(
            (left_inner + right_inner) / 2,
            wt + gd + wt / 2, back_w, wt, 0.0
        )
    )

    # Side walls (left & right of the garage interior)
    push!(obstacles, Rectangle(left_inner - wt / 2, y_interior_center, wt, gd, 0.0))
    push!(obstacles, Rectangle(right_inner + wt / 2, y_interior_center, wt, gd, 0.0))

    # Front left wall / jamb: from x_min to -dw/2 at y ∈ [0, wt]
    left_jamb_right = -dw / 2
    if left_jamb_right > x_min
        w_l = left_jamb_right - x_min
        push!(obstacles, Rectangle((x_min + left_jamb_right) / 2, wt / 2, w_l, wt, 0.0))
    end

    if second_car
        # Second bay centered at x = gw
        push!(
            neighbor_spots, ParkingSpot(
                Pose(gw, y_interior_center, π / 2),
                spot.length, spot.width
            )
        )
        # Parked second car in the right bay
        push!(obstacles, Rectangle(gw, y_interior_center, 4.6, 1.85, π / 2))

        if center_pillar
            # Structural pillar between the two individual doors
            pillar_left = dw / 2
            pillar_right = gw - dw / 2
            if pillar_right > pillar_left
                push!(
                    obstacles, Rectangle(
                        (pillar_left + pillar_right) / 2,
                        wt / 2, pillar_right - pillar_left, wt, 0.0
                    )
                )
            end
        end

        right_jamb_left = gw + dw / 2
        if x_max > right_jamb_left
            w_r = x_max - right_jamb_left
            push!(obstacles, Rectangle((right_jamb_left + x_max) / 2, wt / 2, w_r, wt, 0.0))
        end
    else
        # Front right wall / jamb: from +dw/2 to x_max at y ∈ [0, wt]
        right_jamb_left = dw / 2
        if x_max > right_jamb_left
            w_r = x_max - right_jamb_left
            push!(obstacles, Rectangle((right_jamb_left + x_max) / 2, wt / 2, w_r, wt, 0.0))
        end
    end

    # Opposite side of alley / driveway curb is enforced by bounds.ymin (-aw),
    # and we also add a thin wall outside the garage sides so vehicles cannot
    # enter the space behind the front jambs outside the garage walls.
    if left_inner - wt > x_min
        w_out_l = (left_inner - wt) - x_min
        push!(
            obstacles, Rectangle(
                (x_min + left_inner - wt) / 2,
                y_interior_center, w_out_l, gd, 0.0
            )
        )
    end
    if x_max > right_inner + wt
        w_out_r = x_max - (right_inner + wt)
        push!(
            obstacles, Rectangle(
                (right_inner + wt + x_max) / 2,
                y_interior_center, w_out_r, gd, 0.0
            )
        )
    end

    env = Environment(bounds, obstacles, spot, neighbor_spots)
    return env, vehicle
end

"""
    garage_exit_region(vehicle; door_y=0.0, margin=0.3) -> Function

Return a predicate `pose -> Bool` (accepting a rear-axle `Pose`) that evaluates
to `true` once all four corners of `vehicle` have completely cleared the garage
doorway (`y < door_y - margin`). Intended for passing as `exit_region` to
[`plan_leave`](@ref) and [`compare_parking_strategies`](@ref).
"""
function garage_exit_region(vehicle::Vehicle; door_y::Real = 0.0, margin::Real = 0.3)
    thresh = Float64(door_y) - Float64(margin)
    return function (pose::Pose)
        fp = _footprint_tuple(vehicle, pose)
        return max(fp[1][2], fp[2][2], fp[3][2], fp[4][2]) < thresh
    end
end

"""
    garage_exit_heuristic(vehicle; door_y=0.0, margin=0.3) -> Function

Admissible lower-bound heuristic `pose -> Float64` paired with
[`garage_exit_region`](@ref): returns how far the vehicle's northernmost corner
still needs to move in `-y` to clear `door_y - margin`.
"""
function garage_exit_heuristic(vehicle::Vehicle; door_y::Real = 0.0, margin::Real = 0.3)
    thresh = Float64(door_y) - Float64(margin)
    return function (pose::Pose)
        fp = _footprint_tuple(vehicle, pose)
        ymax = max(fp[1][2], fp[2][2], fp[3][2], fp[4][2])
        return max(0.0, ymax - thresh)
    end
end
