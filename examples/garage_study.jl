# Garage Parking vs. Leaving Study
#
# Why is getting a car *out* of a tight home garage so much easier than
# parking it *in* — even though the bicycle kinematic model is mathematically
# time-reversible?
#
# Run with core analysis only:
#   julia --project=. examples/garage_study.jl
#
# To also save comparison figures, run in an environment that has Plots.jl
# alongside Parking.jl (see README.md).

using Parking
using Printf

# ---------------------------------------------------------------------------
# 1. Build a realistic tight home garage + perpendicular driveway/alley
# ---------------------------------------------------------------------------
vehicle = sedan()
env, _ = garage_parking(;
    garage_width = 3.2,    # interior width (m)
    garage_depth = 6.0,    # interior depth (m)
    door_width = 2.55,   # single garage door opening (m)
    aisle_width = 6.5,    # driveway/alley width in front of the garage (m)
    vehicle = vehicle,
)

@printf(
    "Vehicle: length=%.2f m, width=%.2f m, R_min=%.2f m, R_outer=%.2f m\n",
    vehicle_length(vehicle), vehicle.width,
    min_turning_radius(vehicle), outer_turning_radius(vehicle)
)
@printf(
    "Door clearance margin (centered): %.2f m per side\n\n",
    (2.55 - vehicle.width) / 2
)

# Street/alley approach pose (geometric center)
street_pose = Pose(-5.0, -3.2, 0.0)

# ---------------------------------------------------------------------------
# 2. Compare all parking & leaving strategies side by side
# ---------------------------------------------------------------------------
exit_fn = garage_exit_region(vehicle; door_y = 0.0, margin = 0.3)
exit_h = garage_exit_heuristic(vehicle; door_y = 0.0, margin = 0.3)

cmp = compare_parking_strategies(
    vehicle, env, street_pose;
    clearance = 0.12,
    exit_region = exit_fn,
    exit_heuristic = exit_h,
    n_trials = 80,
    pos_std = 0.08,         # ±8 cm initial alignment error
    θ_std = deg2rad(2.5), # ±2.5° initial heading error
    steer_std = deg2rad(1.5), # ±1.5° steering execution error
)

println(cmp)

# Inspect exact pinch points for nose-in vs. back-in
for opt in cmp.options[1:2]
    println("\n--- $(opt.name) ---")
    println(opt.metrics)
    if opt.robustness !== nothing
        println("  ", opt.robustness)
    end
end

# ---------------------------------------------------------------------------
# 3. Garage door-width sensitivity sweep (nose-in vs. back-in)
# ---------------------------------------------------------------------------
println("\n--- Garage Door Width Sweep (2.3 m -> 3.0 m) ---")
sw = geometry_sweep(
    dw -> garage_parking(; door_width = dw, vehicle = vehicle),
    [2.3, 2.45, 2.6, 2.8, 3.0],
    vehicle, street_pose;
    param_name = "door_width",
    orientations = (:spot, :reverse),
    via_leave = true,
    clearance = 0.1,
)
println(sw)

# ---------------------------------------------------------------------------
# 4. Spatial feasibility map ("Where in the alley should I start my turn?")
# ---------------------------------------------------------------------------
println("\nComputing alley starting-position feasibility map (back-in)...")
fmap = feasibility_map(
    vehicle, env, -7.0:1.5:3.0, -5.0:1.0:-2.0;
    θ = 0.0, orientation = :reverse, via_leave = true,
    clearance = 0.12, max_expand = 15000
)
n_ok = count(fmap.feasible)
println("Feasible starting grid points: $n_ok / $(length(fmap.feasible))")

# ---------------------------------------------------------------------------
# 5. Optional visualization (when Plots.jl is installed in this environment)
# ---------------------------------------------------------------------------
if Base.find_package("Plots") !== nothing
    @eval begin
        using Plots
        fig_cmp = plot_comparison(cmp; show_swept = true, show_robustness = true, ncols = 2)
        savefig(fig_cmp, "garage_comparison.png")

        fig_clr = plot_clearance_profile(cmp)
        savefig(fig_clr, "garage_clearance.png")

        fig_map = plot_feasibility_map(fmap; env = env, metric = :gear_changes)
        savefig(fig_map, "garage_feasibility.png")

        println("\nSaved garage_comparison.png, garage_clearance.png, garage_feasibility.png")
    end
else
    println("\nTip: load Plots.jl (or WGLMakie.jl) in the same environment to render")
    println("  plot_comparison(cmp), plot_clearance_profile(cmp), plot_feasibility_map(fmap; env=env)")
end
