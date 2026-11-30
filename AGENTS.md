# Code and commits
- Format Julia code with [Runic.jl](https://github.com/fredrikekre/Runic.jl) (`runic -i src ext test examples docs/make.jl`), following the recommended 92-character line limit.
- Avoid `Any` in function signatures and hot planner/collision loops, and use an explicit `;` before keyword arguments in calls.
- Add comments or docstrings only when behavior is not obvious from names and types; every exported symbol in `src/Parking.jl` should have a docstring documented in `docs/src/api.md` and `docs/src/zh/api.md`.
- Commit titles follow `component: Brief summary` with a brief prose body; link external issues/PRs as `owner/repo#123`.
- Respect manual user edits to code you wrote; explain concerns and ask before reintroducing modified or deleted code.

# Package conventions
- **Pose frame convention**: `ParkingSpot.center` and user-supplied `start`/`goal` arguments to `plan_park`/`plan_leave` are in **geometric-center** coordinates; internal planning paths, `Trajectory`, and `footprint` use **rear-axle-center** coordinates (`rear_axle_pose` / `center_pose`).
- **Extensions**: plotting backends live in weak-dep extensions (`ext/ParkingPlots` for `Plots`, `ext/ParkingMakie` for `WGLMakie`, which brings in `Makie` and `Bonito`). Declare backend-agnostic stubs in `src/plot_api.jl` and keep core `src/` free of plotting dependencies.
- **Precompilation**: keep the `PrecompileTools` workload in `src/precompile.jl` fast and lightweight (core package only, small grids/budgets).

# Dependencies
- Manage dependencies with `Pkg.add` and `Pkg.rm`; edit `Project.toml` directly only for `[compat]`.
- Keep `Manifest*.toml` git-ignored (never commit manifests).

# Testing and docs
- Full test suite: `julia --project=. -e 'using Pkg; Pkg.test()'`
- Garage analysis example: `julia --project=. examples/garage_study.jl`
- Extension testing: use a separate environment (e.g. git-ignored `parking_dev/`) with `Parking` dev'd alongside `Plots` or `WGLMakie`.
- Documentation is bilingual (`docs/src/` English and `docs/src/zh/` Chinese) and built via `julia --project=docs docs/make.jl`. Keep both language trees and `docs/make.jl` in sync when adding or editing pages.
