using Parking
using Random
using Test

@testset "Parking" begin
    # Build a vehicle and a simple open lot
    vehicle = Vehicle(4.5, 1.8, 2.7)
    bounds = Rectangle(0.0, 0.0, 20.0, 10.0, 0.0)
    spot = ParkingSpot(Pose(0.0, 0.0, 0.0), 5.0, 2.4)
    env = Environment(bounds, Rectangle[], spot)

    @testset "vehicle geometry & presets" begin
        @test vehicle_length(vehicle) ≈ 4.5
        @test min_turning_radius(vehicle) ≈ 2.7 / tan(deg2rad(40))
        @test outer_turning_radius(vehicle) > min_turning_radius(vehicle) + vehicle.width / 2

        fp = footprint(vehicle, Pose(0.0, 0.0, 0.0))
        @test length(fp) == 4
        # Geometric-center pose <-> rear-axle-center pose round-trip
        p = rear_axle_pose(vehicle, 0.0, 0.0, 0.0)
        @test p.x ≈ -(vehicle.Lf - vehicle.Lr) / 2
        c = center_pose(vehicle, p)
        @test c.x ≈ 0.0 atol = 1.0e-12
        @test c.y ≈ 0.0 atol = 1.0e-12
        @test c.θ ≈ 0.0 atol = 1.0e-12

        # Vehicle presets are ordered sensibly by size
        @test vehicle_length(compact_car()) < vehicle_length(sedan()) <
            vehicle_length(suv()) < vehicle_length(pickup_truck())
        @test min_turning_radius(compact_car()) < min_turning_radius(pickup_truck())
    end

    @testset "collision & exact clearance" begin
        @test is_collision(vehicle, Pose(100.0, 0.0, 0.0), env)
        @test !is_collision(vehicle, Pose(0.0, 0.0, 0.0), env)
        @test collision_reason(vehicle, Pose(100.0, 0.0, 0.0), env) == "outside the drivable bounds"
        @test collision_reason(vehicle, Pose(0.0, 0.0, 0.0), env) === nothing

        # Place an obstacle 1.0 m directly ahead of the front bumper
        # Vehicle at (0,0,0) has front bumper at x = vehicle.Lf
        obs = Rectangle(vehicle.Lf + 1.5, 0.0, 1.0, 2.0, 0.0) # spans x ∈ [Lf+1.0, Lf+2.0]
        env_obs = Environment(bounds, [obs], spot)
        det = clearance_details(vehicle, Pose(0.0, 0.0, 0.0), env_obs)
        @test det.distance ≈ 1.0 atol = 1.0e-9
        @test det.obstacle_index == 1
        @test det.corner in (:front_left, :front_right)
        @test min_clearance(vehicle, Pose(0.0, 0.0, 0.0), env_obs) ≈ 1.0 atol = 1.0e-9

        # Inside empty lot, closest boundary is top/bottom at y = ±5.0, car half-width = 0.9
        det_b = clearance_details(vehicle, Pose(0.0, 0.0, 0.0), env)
        @test det_b.obstacle_index == 0
        @test det_b.distance ≈ 5.0 - 0.9 atol = 1.0e-9

        # Sub-stepped segment check catches thin walls between endpoints
        thin_wall = Rectangle(vehicle.Lf + 0.4, 0.0, 0.1, 4.0, 0.0)
        env_wall = Environment(bounds, [thin_wall], spot)
        @test !segment_clear(vehicle, Pose(0.0, 0.0, 0.0), 2.0, 0.0, 1.0, env_wall)
    end

    @testset "step_vehicle kinematics & reversibility" begin
        p0 = Pose(0.0, 0.0, 0.0)
        p1 = step_vehicle(vehicle, p0, 2.0, 0.0, 0.5)
        @test p1.x ≈ 1.0
        @test p1.y ≈ 0.0

        p2 = step_vehicle(vehicle, p0, 2.0, deg2rad(20), 0.5)
        @test p2.θ ≈ (2.0 / vehicle.wheelbase) * tan(deg2rad(20)) * 0.5

        # Exact time-reversibility of the bicycle model
        p_back = step_vehicle(vehicle, p2, -2.0, deg2rad(20), 0.5)
        @test p_back.x ≈ p0.x atol = 1.0e-12
        @test p_back.y ≈ p0.y atol = 1.0e-12
        @test p_back.θ ≈ p0.θ atol = 1.0e-12
    end

    @testset "plan_park in open lot" begin
        res = plan_park(vehicle, env, Pose(6.0, 0.0, 0.0); clearance = 0.0)
        @test res.status == SUCCESS
        @test res.expanded > 0
        @test length(res.controls) == length(res.path) - 1
        @test path_clear(vehicle, res.path, env)
        shift = (vehicle.Lf - vehicle.Lr) / 2
        @test res.path[1].x ≈ 6.0 - shift
        @test res.path[end].x ≈ -shift atol = 0.4
        # Straight action should allow 0 gear changes on an aligned open lot
        m = analyze_maneuver(vehicle, env, res)
        @test m.success
        @test m.gear_changes == 0
    end

    @testset "plan_park with obstacles & scenarios" begin
        env_par, veh_par = parallel_parking()
        res_par = plan_park(veh_par, env_par, Pose(4.0, -1.0, 0.0); clearance = 0.15)
        @test res_par.status == SUCCESS
        @test path_clear(veh_par, res_par.path, env_par)

        # Perpendicular parking: nose-in & back-in orientation options
        env_perp, veh_perp = perpendicular_parking(; nose_in = true)
        res_in = plan_park(
            veh_perp, env_perp, Pose(-6.0, -2.0, 0.0);
            orientation = :spot, clearance = 0.15
        )
        @test res_in.status == SUCCESS
        @test path_clear(veh_perp, res_in.path, env_perp)

        res_rev = plan_park(
            veh_perp, env_perp, Pose(-6.0, -2.0, 0.0);
            orientation = :reverse, clearance = 0.15
        )
        @test res_rev.status == SUCCESS
        @test path_clear(veh_perp, res_rev.path, env_perp)

        res_either = plan_park(
            veh_perp, env_perp, Pose(-6.0, -2.0, 0.0);
            orientation = :either, clearance = 0.15
        )
        @test res_either.status == SUCCESS

        # Angled parking & three-row parking
        env_ang, veh_ang = angled_parking()
        res_ang = plan_park(veh_ang, env_ang, Pose(-6.0, -2.5, 0.0); clearance = 0.15)
        @test res_ang.status == SUCCESS

        env_3r, veh_3r = three_rows_parking()
        res_3r = plan_park(veh_3r, env_3r, Pose(-8.0, -2.5, 0.0); clearance = 0.15)
        @test res_3r.status == SUCCESS
    end

    @testset "plan_leave (default, explicit goal, exit region)" begin
        env3, veh3 = perpendicular_nose_out()
        start = env3.spot.center
        res = plan_leave(veh3, env3, start; clearance = 0.15)
        @test res.status == SUCCESS
        @test res.expanded > 0
        @test path_clear(veh3, res.path, env3)

        # Garage leave to explicit street goal and to open exit region
        env_g, veh_g = garage_parking()
        street = Pose(-5.0, -3.2, 0.0)
        res_goal = plan_leave(
            veh_g, env_g, env_g.spot.center;
            goal = street, clearance = 0.12
        )
        @test res_goal.status == SUCCESS
        @test path_clear(veh_g, res_goal.path, env_g)

        exit_fn = garage_exit_region(veh_g)
        exit_h = garage_exit_heuristic(veh_g)
        res_zone = plan_leave(
            veh_g, env_g, env_g.spot.center;
            exit_region = exit_fn, exit_heuristic = exit_h,
            clearance = 0.12
        )
        @test res_zone.status == SUCCESS
        @test exit_fn(res_zone.path[end])
        @test res_zone.expanded < res_goal.expanded
    end

    @testset "garage parking, reversal & park-vs-leave asymmetry" begin
        env_g, veh_g = garage_parking()
        street = Pose(-5.0, -3.2, 0.0)

        # Reversing a leave maneuver produces a collision-free, kinematically valid park maneuver
        res_leave = plan_leave(
            veh_g, env_g, env_g.spot.center;
            goal = street, clearance = 0.12
        )
        @test res_leave.status == SUCCESS
        res_park_rev = reverse_maneuver(res_leave)
        @test res_park_rev.status == SUCCESS
        @test path_clear(veh_g, res_park_rev.path, env_g)

        # Replay reversed controls from start -> should land at the original spot pose
        replayed = simulate(veh_g, res_park_rev.path[1], res_park_rev.controls)
        @test hypot(
            replayed[end].x - res_leave.path[1].x,
            replayed[end].y - res_leave.path[1].y
        ) < 1.0e-9

        # plan_park_via_leave wrapper
        res_via = plan_park_via_leave(
            veh_g, env_g, street;
            orientation = :spot, clearance = 0.12
        )
        @test res_via.status == SUCCESS
        @test path_clear(veh_g, res_via.path, env_g)

        # Robustness asymmetry: leaving the garage is much more forgiving than
        # entering along the exact time-reversed path!
        rob_leave = robustness_analysis(
            veh_g, env_g, res_leave;
            n_trials = 60, rng = MersenneTwister(123)
        )
        rob_enter = robustness_analysis(
            veh_g, env_g, res_park_rev;
            n_trials = 60, rng = MersenneTwister(123)
        )
        @test 0.0 <= rob_enter.survival_rate <= 1.0
        @test 0.0 <= rob_leave.survival_rate <= 1.0
        @test rob_leave.survival_rate > rob_enter.survival_rate

        # Two-car garage with center pillar builds cleanly and is solvable
        env_2c, veh_2c = garage_parking(;
            second_car = true, center_pillar = true,
            aisle_width = 7.0
        )
        @test length(env_2c.neighbor_spots) == 1
        res_2c = plan_park_via_leave(
            veh_2c, env_2c, Pose(-5.0, -3.5, 0.0);
            orientation = :reverse, clearance = 0.1
        )
        @test res_2c.status == SUCCESS
    end

    @testset "trajectory, refinement & simulation" begin
        env4, veh4 = build_lot()
        res = plan_park(veh4, env4, Pose(6.0, 0.0, 0.0); clearance = 0.0)
        traj = trajectory(res.path; dt = 0.5)
        @test duration(traj) ≈ 0.5 * (length(res.path) - 1)
        @test traj(0.0).x ≈ res.path[1].x

        # Trajectory from PlanResult & accurate forward/reverse simulation
        traj2 = trajectory(res)
        @test duration(traj2) ≈ duration(traj)
        sim_poses = simulate(veh4, traj2)
        @test !isempty(sim_poses)
        @test hypot(
            sim_poses[end].x - res.path[end].x,
            sim_poses[end].y - res.path[end].y
        ) < 0.5

        # Refined path is denser and collision-free
        env_g, veh_g = garage_parking()
        res_g = plan_park_via_leave(veh_g, env_g, Pose(-5.0, -3.2, 0.0); clearance = 0.12)
        ref1 = refine_path(veh_g, env_g, res_g; n_interp = 4)
        ref2 = refine_path(veh_g, env_g, res_g.path; n_interp = 4)
        @test length(ref1) > length(res_g.path)
        @test length(ref2) > length(res_g.path)
        @test path_clear(veh_g, ref1, env_g)
        @test path_clear(veh_g, ref2, env_g)
    end

    @testset "analysis toolkit (metrics, comparison, maps, sweeps)" begin
        env_g, veh_g = garage_parking()
        street = Pose(-5.0, -3.2, 0.0)

        # Clearance profile & swept footprint
        res = plan_park_via_leave(
            veh_g, env_g, street;
            orientation = :reverse, clearance = 0.12
        )
        prof = clearance_profile(veh_g, env_g, res)
        @test length(prof.arc_length) == length(prof.distances)
        @test prof.min_clearance > 0.0
        @test prof.distances[prof.pinch_index] ≈ prof.min_clearance

        sf = swept_footprint(veh_g, res)
        @test sf.swept_area > vehicle_length(veh_g) * veh_g.width
        @test length(sf.front_left) == length(sf.poses)

        m = analyze_maneuver(veh_g, env_g, res)
        @test m.success
        @test m.total_length ≈ m.forward_length + m.reverse_length
        @test m.min_clearance ≈ prof.min_clearance atol = 1.0e-9
        @test occursin("ManeuverMetrics", sprint(show, m))

        # Strategy comparison
        cmp = compare_parking_strategies(
            veh_g, env_g, street;
            clearance = 0.12,
            exit_region = garage_exit_region(veh_g),
            exit_heuristic = garage_exit_heuristic(veh_g),
            n_trials = 20
        )
        @test length(cmp.options) == 8
        @test all(opt -> opt.metrics.success, cmp.options)
        @test occursin("StrategyComparison", sprint(show, cmp))

        # Feasibility map (small 2x2 grid for fast unit test)
        fmap = feasibility_map(
            veh_g, env_g, [-5.0, -3.0], [-3.5, -2.5];
            θ = 0.0, orientation = :reverse,
            clearance = 0.1, max_expand = 15000
        )
        @test size(fmap.feasible) == (2, 2)
        @test any(fmap.feasible)

        # Geometry sweep over garage door widths
        sw = geometry_sweep(
            dw -> garage_parking(; door_width = dw, vehicle = veh_g),
            [2.6, 3.0], veh_g, street;
            param_name = "door_width",
            orientations = (:spot, :reverse),
            clearance = 0.1, max_expand = 20000
        )
        @test length(sw.values) == 2
        @test all(m -> m.success, sw.metrics[:spot])
        @test occursin("GeometrySweep", sprint(show, sw))
    end
end
