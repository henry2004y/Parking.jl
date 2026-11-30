# Collision detection and exact clearance geometry
#
# The vehicle footprint and obstacles are both convex quadrilaterals, so we use
# the Separating Axis Theorem (SAT) to test convex-polygon intersection and
# exact vertex-edge distances for minimum clearance queries. Allocation-free
# 4-tuple helpers keep the planner's hot loop fast.

const Quad = NTuple{4, Tuple{Float64, Float64}}

# Allocation-free 4-corner tuple for a Rectangle.
@inline function _corners_tuple(r::Rectangle)::Quad
    hl = r.L / 2
    hw = r.W / 2
    c = cos(r.θ)
    s = sin(r.θ)
    cx = r.cx
    cy = r.cy
    return (
        (cx + hl * c - hw * s, cy + hl * s + hw * c),
        (cx + hl * c + hw * s, cy + hl * s - hw * c),
        (cx - hl * c + hw * s, cy - hl * s - hw * c),
        (cx - hl * c - hw * s, cy - hl * s + hw * c),
    )
end

@inline function _quad_aabb(q::Quad)
    x1 = min(q[1][1], q[2][1], q[3][1], q[4][1])
    x2 = max(q[1][1], q[2][1], q[3][1], q[4][1])
    y1 = min(q[1][2], q[2][2], q[3][2], q[4][2])
    y2 = max(q[1][2], q[2][2], q[3][2], q[4][2])
    return x1, x2, y1, y2
end

@inline function _project_quad(q::Quad, ax::Float64, ay::Float64)
    d1 = q[1][1] * ax + q[1][2] * ay
    d2 = q[2][1] * ax + q[2][2] * ay
    d3 = q[3][1] * ax + q[3][2] * ay
    d4 = q[4][1] * ax + q[4][2] * ay
    return min(d1, d2, d3, d4), max(d1, d2, d3, d4)
end

@inline function _sat_quads(qA::Quad, qB::Quad)::Bool
    # Because rectangles have parallel opposite edges, testing 2 adjacent edges
    # of each quad suffices for SAT (4 axes instead of 8).
    for (p, q) in ((qA[1], qA[2]), (qA[2], qA[3]), (qB[1], qB[2]), (qB[2], qB[3]))
        ax = p[2] - q[2]
        ay = q[1] - p[1]
        minA, maxA = _project_quad(qA, ax, ay)
        minB, maxB = _project_quad(qB, ax, ay)
        if maxA < minB || maxB < minA
            return false
        end
    end
    return true
end

"""
    project_poly(poly, axis)

Project the polygon vertices onto an axis, returning `(min, max)`.
"""
function project_poly(poly, axis)
    ax, ay = Float64(axis[1]), Float64(axis[2])
    lo = Inf
    hi = -Inf
    for v in poly
        d = v[1] * ax + v[2] * ay
        d < lo && (lo = d)
        d > hi && (hi = d)
    end
    return lo, hi
end

"""
    sat_collision(polyA, polyB) -> Bool

Separating Axis Theorem: if the two convex polygons have a separating axis, they
do not intersect. We test every edge normal of both polygons as a candidate
separating axis.
"""
function sat_collision(polyA, polyB)
    for poly in (polyA, polyB)
        n = length(poly)
        for i in 1:n
            a = poly[i]
            b = poly[mod1(i + 1, n)]
            axis = (a[2] - b[2], b[1] - a[1])   # edge normal
            minA, maxA = project_poly(polyA, axis)
            minB, maxB = project_poly(polyB, axis)
            if maxA < minB || maxB < minA
                return false  # found a separating axis
            end
        end
    end
    return true
end

"""
    _aabb(r::Rectangle) -> (xmin, xmax, ymin, ymax)

Return the rectangle's world-coordinate axis-aligned bounding box, used for
collision broad-phase pruning.
"""
function _aabb(r::Rectangle)
    return _quad_aabb(_corners_tuple(r))
end

"""
    _aabb_overlap(ax1, ax2, ay1, ay2, bx1, bx2, by1, by2) -> Bool

Test whether two axis-aligned bounding boxes overlap.
"""
@inline function _aabb_overlap(ax1, ax2, ay1, ay2, bx1, bx2, by1, by2)
    return ax1 <= bx2 && ax2 >= bx1 && ay1 <= by2 && ay2 >= by1
end

"""
    is_collision(vehicle, pose, env) -> Bool

Test whether the vehicle at the given pose collides with the bounds or any
obstacle. A broad-phase prune is done first using the footprint's bounding box,
and SAT narrow-phase checks are performed only on obstacles whose boxes overlap.
"""
function is_collision(vehicle::Vehicle, pose::Pose, env::Environment)
    fp = _footprint_tuple(vehicle, pose)
    b = env.bounds
    xmin, xmax = b.cx - b.L / 2, b.cx + b.L / 2
    ymin, ymax = b.cy - b.W / 2, b.cy + b.W / 2
    fx1, fx2, fy1, fy2 = _quad_aabb(fp)
    if fx1 < xmin || fx2 > xmax || fy1 < ymin || fy2 > ymax
        return true
    end
    for o in env.obstacles
        oc = _corners_tuple(o)
        ox1, ox2, oy1, oy2 = _quad_aabb(oc)
        _aabb_overlap(fx1, fx2, fy1, fy2, ox1, ox2, oy1, oy2) || continue
        if _sat_quads(fp, oc)
            return true
        end
    end
    return false
end

"""
    collision_reason(vehicle, pose, env) -> Union{String, Nothing}

If the pose is in collision, return a reason string (out of bounds / overlaps
obstacle i); otherwise return `nothing`. Used by the planner to give readable
diagnostics when the start/goal is in collision.
"""
function collision_reason(vehicle::Vehicle, pose::Pose, env::Environment)
    fp = _footprint_tuple(vehicle, pose)
    b = env.bounds
    xmin, xmax = b.cx - b.L / 2, b.cx + b.L / 2
    ymin, ymax = b.cy - b.W / 2, b.cy + b.W / 2
    fx1, fx2, fy1, fy2 = _quad_aabb(fp)
    if fx1 < xmin || fx2 > xmax || fy1 < ymin || fy2 > ymax
        return "outside the drivable bounds"
    end
    for (i, o) in enumerate(env.obstacles)
        oc = _corners_tuple(o)
        ox1, ox2, oy1, oy2 = _quad_aabb(oc)
        _aabb_overlap(fx1, fx2, fy1, fy2, ox1, ox2, oy1, oy2) || continue
        if _sat_quads(fp, oc)
            return "overlaps obstacle $i"
        end
    end
    return nothing
end

# ---------------------------------------------------------------------------
# Exact convex-polygon distance & minimum clearance
# ---------------------------------------------------------------------------

# Closest point on segment ab to point p, plus squared distance.
@inline function _closest_point_on_segment(
        p::Tuple{Float64, Float64},
        a::Tuple{Float64, Float64},
        b::Tuple{Float64, Float64}
    )
    abx = b[1] - a[1]
    aby = b[2] - a[2]
    len2 = abx * abx + aby * aby
    if len2 <= 1.0e-18
        dx = p[1] - a[1]
        dy = p[2] - a[2]
        return a, dx * dx + dy * dy
    end
    t = clamp(((p[1] - a[1]) * abx + (p[2] - a[2]) * aby) / len2, 0.0, 1.0)
    qx = a[1] + t * abx
    qy = a[2] + t * aby
    dx = p[1] - qx
    dy = p[2] - qy
    return (qx, qy), dx * dx + dy * dy
end

# Exact Euclidean distance between two non-overlapping quads, returning
# (distance, closest_pt_on_A, closest_pt_on_B, corner_idx_on_A_or_0).
function _quad_distance_details(qA::Quad, qB::Quad)
    if _sat_quads(qA, qB)
        return 0.0, qA[1], qB[1], 1
    end
    best_d2 = Inf
    best_pA = qA[1]
    best_pB = qB[1]
    best_corner = 1

    # Vertices of A against edges of B
    for i in 1:4
        p = qA[i]
        for j in 1:4
            a = qB[j]
            b = qB[j == 4 ? 1 : j + 1]
            q, d2 = _closest_point_on_segment(p, a, b)
            if d2 < best_d2
                best_d2 = d2
                best_pA = p
                best_pB = q
                best_corner = i
            end
        end
    end

    # Vertices of B against edges of A
    for j in 1:4
        p = qB[j]
        for i in 1:4
            a = qA[i]
            b = qA[i == 4 ? 1 : i + 1]
            q, d2 = _closest_point_on_segment(p, a, b)
            if d2 < best_d2
                best_d2 = d2
                best_pA = q
                best_pB = p
                # Associate with nearer endpoint corner of edge i
                best_corner = hypot(q[1] - a[1], q[2] - a[2]) <= hypot(q[1] - b[1], q[2] - b[2]) ?
                    i : (i == 4 ? 1 : i + 1)
            end
        end
    end

    return sqrt(best_d2), best_pA, best_pB, best_corner
end

const CORNER_NAMES = (:front_left, :front_right, :rear_right, :rear_left)

"""
    ClearanceInfo

Detailed minimum-clearance query result at a single vehicle pose:
- `distance`: minimum Euclidean distance to any obstacle or drivable boundary (m);
  `<= 0.0` indicates collision or out-of-bounds.
- `obstacle_index`: index into `env.obstacles` of the nearest obstacle, or `0` if
  the drivable boundary is closest.
- `corner`: symbol naming the closest vehicle corner
  (`:front_left`, `:front_right`, `:rear_right`, or `:rear_left`).
- `vehicle_point`: `(x, y)` coordinates on the vehicle footprint.
- `obstacle_point`: `(x, y)` coordinates on the nearest obstacle or boundary.
"""
struct ClearanceInfo
    distance::Float64
    obstacle_index::Int
    corner::Symbol
    vehicle_point::Tuple{Float64, Float64}
    obstacle_point::Tuple{Float64, Float64}
end

"""
    clearance_details(vehicle, pose, env) -> ClearanceInfo

Compute the exact minimum clearance from the vehicle footprint at `pose` to all
obstacles and the drivable boundary in `env`, along with the closest points and
nearest vehicle corner.
"""
function clearance_details(vehicle::Vehicle, pose::Pose, env::Environment)
    fp = _footprint_tuple(vehicle, pose)
    b = env.bounds
    xmin, xmax = b.cx - b.L / 2, b.cx + b.L / 2
    ymin, ymax = b.cy - b.W / 2, b.cy + b.W / 2

    best_d = Inf
    best_obs = 0
    best_corner = 1
    best_vp = fp[1]
    best_op = fp[1]

    # Distance to the four axis-aligned drivable boundary walls
    for i in 1:4
        x, y = fp[i]
        d_left = x - xmin
        d_right = xmax - x
        d_bottom = y - ymin
        d_top = ymax - y
        if d_left < best_d
            best_d = d_left; best_obs = 0; best_corner = i
            best_vp = (x, y); best_op = (xmin, y)
        end
        if d_right < best_d
            best_d = d_right; best_obs = 0; best_corner = i
            best_vp = (x, y); best_op = (xmax, y)
        end
        if d_bottom < best_d
            best_d = d_bottom; best_obs = 0; best_corner = i
            best_vp = (x, y); best_op = (x, ymin)
        end
        if d_top < best_d
            best_d = d_top; best_obs = 0; best_corner = i
            best_vp = (x, y); best_op = (x, ymax)
        end
    end

    # Distance to each obstacle
    for (idx, o) in enumerate(env.obstacles)
        oc = _corners_tuple(o)
        d, vp, op, ci = _quad_distance_details(fp, oc)
        if d < best_d
            best_d = d
            best_obs = idx
            best_corner = ci
            best_vp = vp
            best_op = op
        end
    end

    return ClearanceInfo(best_d, best_obs, CORNER_NAMES[best_corner], best_vp, best_op)
end

"""
    min_clearance(vehicle, pose, env) -> Float64

Return the exact minimum Euclidean distance (meters) from the vehicle footprint at
`pose` to the nearest obstacle or drivable boundary. Returns `<= 0.0` when in
collision.
"""
function min_clearance(vehicle::Vehicle, pose::Pose, env::Environment)
    return clearance_details(vehicle, pose, env).distance
end

"""
    path_clear(vehicle, path, env) -> Bool

Check that every pose along the entire path is collision-free (used to verify results).
"""
function path_clear(vehicle::Vehicle, path, env::Environment)
    for p in path
        if is_collision(vehicle, p, env)
            return false
        end
    end
    return true
end
