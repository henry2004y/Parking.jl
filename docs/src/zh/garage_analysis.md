# 车库泊入与驶离分析

在狭窄的家用车库里停车时，几乎每个人都会注意到一种直觉上的反差：**把车从车库里开出来非常轻松，但把车停进去却往往需要反复修正甚至多次揉库。**

然而在自行车运动学模型下，车辆运动在数学上是**时间可逆**的：如果控制序列 `(v, δ, dt)` 能把车安全地从车库开到路面上，那么把该序列反序并取反速度 `(-v, δ, dt)`，就必然能把车从路面无碰撞地停回车库。

`Parking.jl` 提供了真实的家用车库场景与量化分析工具箱，帮助你研究这种“进难出易”的不对称性，并通过可视化直观对比不同泊车策略。

## 为什么驶离比泊入容易得多？

在仿真与分析中可以直接观察到四个核心原因：

1. **误差放大不对称（扩张漏斗 vs. 穿针引线）**：
   驶离车库时，车辆起始时已对准狭窄车库门，初始位姿或转向操作的小误差（`Δx, Δy, Δθ, Δδ`）是在通过门柱**之后**才在开阔车道中累积发散；而沿同一条路径倒放泊入时，同样大小的误差会在到达门柱**之前**不断放大，极易刮蹭门框。
2. **目标集合大小不对称**：
   泊入必须精准落入狭窄的车位容差框内；而驶离只需要抵达开阔车道或院子里的**任意**安全位置（[`garage_exit_region`](@ref)）。
3. **前轮转向不对称（车头泊入 vs. 倒车入库）**：
   因为车辆由前轮转向、后轴充当瞬时枢轴，**倒车入库**让作为旋转支点的后轴先进入窄门，同时把扫掠半径更大的前悬留在开阔车道里摆动，通常需要更少的换挡次数和更窄的通道宽度，并且下次出门可以直接正向开出。
4. **搜索不对称（“逆向驶离规划”技巧）**：
   即便是路径规划算法，从狭窄车库向外扩张也比从外部向窄门穿入少得多地陷入死胡同。[`plan_park_via_leave`](@ref) 先求解更简单的驶离问题，再用 [`reverse_maneuver`](@ref) 将路径与控制量时间反转，往往可将搜索节点数降低 3–5 倍。

## 运行车库对比研究

```julia
using Parking

vehicle = sedan()                       # 也内置 compact_car()、suv()、pickup_truck()
env, _ = garage_parking(;
    garage_width = 3.2,
    garage_depth = 6.0,
    door_width   = 2.55,
    aisle_width  = 6.5,
    vehicle      = vehicle,
)

street_pose = Pose(-5.0, -3.2, 0.0)
exit_fn = garage_exit_region(vehicle)
exit_h  = garage_exit_heuristic(vehicle)

cmp = compare_parking_strategies(vehicle, env, street_pose;
    clearance      = 0.12,
    exit_region    = exit_fn,
    exit_heuristic = exit_h,
    n_trials       = 80,
)
println(cmp)
```

该调用会并排对比多种真实策略：换挡次数（揉库次数）、总路径长度、精确最小净距与最窄卡点车角、车身扫掠面积、搜索节点数，以及在模拟人类对准与转向误差下的蒙特卡洛安全通过率（[`robustness_analysis`](@ref)）。

## 可视化不同方案

在环境中加载 `Plots` 或 `WGLMakie` 即可直接绘图：

```julia
using Plots   # 或：using WGLMakie

# 多子图对比：轨迹、换挡点、车身扫掠包络、误差扰动漏斗（绿=安全，红=碰撞）与最窄卡点
plot_comparison(cmp; show_swept = true, show_robustness = true)

# 各策略沿途的精确最小障碍物净距曲线
plot_clearance_profile(cmp)

# “在车道哪里开始打方向最好入库？”——起始位置可行性与换挡次数热力图
fmap = feasibility_map(vehicle, env, -7.0:1.0:3.0, -5.0:0.75:-2.0;
                       θ = 0.0, orientation = :reverse, clearance = 0.12)
plot_feasibility_map(fmap; env = env, metric = :gear_changes)
```

## 车库尺寸与车型敏感性扫描

使用 [`geometry_sweep`](@ref) 可以扫描车库门宽或车道宽度，对比车头入库与倒车入库在不同尺寸和车型（例如 `sedan()` 与 `suv()`）下的可行性边界：

```julia
sw = geometry_sweep(
    dw -> garage_parking(; door_width = dw, vehicle = suv()),
    [2.4, 2.6, 2.8, 3.0],
    suv(), street_pose;
    param_name = "door_width",
    orientations = (:spot, :reverse),
    clearance = 0.10,
)
println(sw)
```

完整的可运行脚本见仓库中的 `examples/garage_study.jl`。
