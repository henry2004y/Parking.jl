module Parking

# Core module layout
include("vehicle.jl")       # Vehicle dynamics model and presets
include("environment.jl")   # Parking-lot & garage environment
include("collision.jl")     # Collision detection & exact clearance geometry
include("planner.jl")       # Hybrid-A* path planning, reversal & refinement
include("scenarios.jl")     # Scenario factory (lots, streets, garages)
include("simulation.jl")    # Trajectory simulation & open-loop rollout
include("analysis.jl")      # Quantitative parking/leaving analysis toolkit
include("plot_api.jl")      # Plotting API (implementations in extensions)
include("precompile.jl")    # PrecompileTools workload for fast startup / TTFP

export Vehicle, Pose, Rectangle, ParkingSpot, Environment,
    vehicle_length, min_turning_radius, outer_turning_radius,
    compact_car, sedan, suv, pickup_truck,
    footprint, corners, spot_corners, rear_axle_pose, center_pose,
    is_collision, path_clear, collision_reason,
    ClearanceInfo, min_clearance, clearance_details, segment_clear,
    inflate_rect, with_clearance, build_lot,
    parallel_parking, perpendicular_parking, perpendicular_nose_out,
    three_rows_parking, angled_parking, garage_parking,
    garage_exit_region, garage_exit_heuristic,
    Control, PlanResult, PlanStatus,
    SUCCESS, NO_PATH_FOUND, START_IN_COLLISION, GOAL_IN_COLLISION,
    plan_park, plan_leave, plan_park_via_leave, step_vehicle,
    reverse_path, reverse_controls, reverse_maneuver,
    simulate, refine_path,
    Trajectory, trajectory, duration,
    ClearanceProfile, clearance_profile,
    SweptFootprint, swept_footprint,
    ManeuverMetrics, analyze_maneuver,
    RobustnessResult, robustness_analysis,
    StrategyOption, StrategyComparison, compare_parking_strategies,
    FeasibilityMap, feasibility_map,
    GeometrySweep, geometry_sweep

end # module
