# Precompilation workload using PrecompileTools
#
# Exercises the core geometry, collision, planning, simulation, and analysis
# pipelines on compact, fast scenarios so first-call latency (TTFP) is minimal
# while keeping package precompilation time low.

using PrecompileTools: @setup_workload, @compile_workload

@setup_workload begin
    veh = sedan()
    env_open, _ = build_lot(; length = 14.0, width = 8.0)
    env_gar, _ = garage_parking(;
        garage_width = 3.4, garage_depth = 6.0,
        door_width = 2.7, aisle_width = 6.5,
        aisle_length = 18.0, vehicle = veh
    )
    start_open = Pose(4.0, 0.0, 0.0)
    start_gar = Pose(-4.5, -3.0, 0.0)

    @compile_workload begin
        # Geometry, vehicle presets & exact clearance
        _ = compact_car()
        _ = suv()
        _ = pickup_truck()
        _ = vehicle_length(veh)
        _ = min_turning_radius(veh)
        _ = outer_turning_radius(veh)
        p_ra = rear_axle_pose(veh, start_open)
        _ = center_pose(veh, p_ra)
        _ = footprint(veh, p_ra)
        _ = is_collision(veh, p_ra, env_open)
        _ = collision_reason(veh, p_ra, env_open)
        _ = min_clearance(veh, p_ra, env_open)
        _ = clearance_details(veh, p_ra, env_open)

        # Core planning (park, leave, reversed-exit, exit-region)
        res_open = plan_park(
            veh, env_open, start_open;
            clearance = 0.0, dx = 0.5, dy = 0.5,
            dθ = deg2rad(20), n_steer = 3, max_expand = 1500
        )
        if res_open.status == SUCCESS
            _ = refine_path(veh, env_open, res_open; n_interp = 2)
            _ = refine_path(veh, env_open, res_open.path; n_interp = 2)
            tr = trajectory(res_open)
            _ = duration(tr)
            _ = tr(0.0)
            _ = simulate(veh, tr)
            _ = simulate(veh, res_open.path[1], res_open.controls; n_sub = 2)
            _ = reverse_maneuver(res_open)
            _ = clearance_profile(veh, env_open, res_open; n_sub = 2)
            _ = swept_footprint(veh, res_open; n_sub = 2)
            _ = analyze_maneuver(veh, env_open, res_open; n_sub = 2)
            _ = robustness_analysis(
                veh, env_open, res_open;
                n_trials = 4, n_sub = 2
            )
        end

        # Garage leave (explicit goal + exit region), strategy comparison, maps
        exit_fn = garage_exit_region(veh)
        exit_h = garage_exit_heuristic(veh)
        _ = plan_leave(
            veh, env_gar, env_gar.spot.center;
            exit_region = exit_fn, exit_heuristic = exit_h,
            clearance = 0.1, dx = 0.5, dy = 0.5,
            dθ = deg2rad(20), n_steer = 3, max_expand = 500
        )
        _ = compare_parking_strategies(
            veh, env_open, start_open;
            include_reversed_exit = true,
            check_robustness = true,
            n_trials = 3, clearance = 0.0,
            dx = 0.5, dy = 0.5, dθ = deg2rad(20),
            n_steer = 3, max_expand = 1000
        )
        _ = feasibility_map(
            veh, env_open, [3.0], [0.0];
            clearance = 0.0, dx = 0.5, dy = 0.5,
            dθ = deg2rad(20), n_steer = 3, max_expand = 1000
        )
        _ = geometry_sweep(
            _ -> env_open, [1.0], veh, start_open;
            orientations = (:spot,), clearance = 0.0,
            dx = 0.5, dy = 0.5, dθ = deg2rad(20),
            n_steer = 3, max_expand = 1000
        )
    end
end
