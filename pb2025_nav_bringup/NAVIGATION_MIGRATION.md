# 实机导航候选配置与回退

本次只修改 sentry_ws/src 中已有的包。在 `pb2025_nav_bringup/config/reality/nav2_params_rmsim.yaml` 保留一套独立候选，不更换原两份实机参数、服务或运行中的程序。候选以 RMUC 2027 对局实际加载的导航参数为基准。此前独立的航向验证包不在依赖中。

## 行为和边界

- `pb_nav2_plugins` 的 ClearancePlanner 采用 Theta*、净空优化和整条路径复核，包括缓存路线。目标被占用或目标附近没有有效路线时，按照 RMSim 的环形搜索检查 0.50 m 范围内的可用端点，候选净空至少 0.36 m，验证连接不穿墙。调整后的路径不缓存。下一次规划会重新尝试原目标。日志会报告偏移距离，验收应单独核对原目标与实际路径端点。
- 常规路线及再规划失败后，尝试参照仿真的窄路分支，搜索阈值 0.31 m，路线和终点阈值分别是 0.33、0.30 m。它只放宽全局路线偏好。局部停车扫掠仍保留完整外接包络，即使全局规划成功，也可能拒绝继续移动。没有把受阻的真实起点直接挪到其他位置。
- `pb_omni_pid_pursuit_controller` 中增加可选的 PredictivePursuit。四步候选预测和五步路径修正，结合曲率、速度变化率、横向惯性、整车扫掠和终端制动。保留原 OmniPidPursuitController。候选不复制仿真高速下限、赛道专属策略和放宽车身碰撞检查的分支。碰撞包络、反应延时、减速度和加加速度均待实测。
- 保留本地及全局原有障碍层。额外的全局近障层只确认相邻的不同时间戳点云，超时清除。没有复制仿真的地形真值文件或场地专属外参。
- BackUpFreeSpace 选择可通行方向和距离，使用运动时的坐标变换。未知栅格、通道被占用、地图过期或取消时不会继续脱困。实机先前出现过的方向偏差有独立坐标单测。原有两份配置仍选择原生 BackUp。
- 候选保留上一版独立导航参考朝向及过期状态处理。没有修改实体转轴或共用执行控制器。不会把过期里程计补写成当前时间。既有数据的时延问题仍须独立复测。

## 2026-12-16 比赛导航参数

参考 RMSim 的 `external-20261214T101912Z-46880/navigation/20261214T101912Z-24744/parameters.yaml` 和 `aim_sentry/drive-profile.json`。比赛控制器合速度上限为 4.5 m/s。车包的 4.7 m/s 是底盘限制。普通和快速实机配置仍分别为 1.0 和 3.0 m/s。

- 控制器频率 32 Hz，平滑器频率 40 Hz，局部代价地图更新 15 Hz。普通平移加速度 4.3 m/s²，路径跟踪减速度 4.5 m/s²，横向加速度参数 5.5 m/s²，平移加加速度 16 m/s³。平滑器单轴限制沿用仿真整形前的合成数值，不能视为实车加速能力。
- 保留实机速度坐标转换、里程计时效要求、圆形车身包络和已有膨胀层。平滑器的角速度分量与独立自转请求分开处理。这里没有改动小陀螺、共用执行控制、底盘功率或电机参数。
- 保持当前位置的路径查找范围，独立扩大预测位置的投影范围，覆盖延时、九个预测步和前视距离。使用 24 × 24 m 局部代价地图以保留完整停车扫掠。16 × 16 m 版本在长直道上会过早触及栅格边缘。局部障碍物标记上限为 8 m，扩图不代表雷达和地形点云在该范围内必然可用。上车前尚需验证观测范围和真实停车距离。

## 隔离复测

在 `~/sentry_ws/src/pb2025_sentry_nav` 目录使用仅含 Humble 的构建环境，不加载原实机的 install。下列测试使用合成 TF、里程计、栅格与点云，并把所有速度输出改到测试命名空间。只使用空闲的本机隔离域，不启动整车。

```bash
source /opt/ros/humble/setup.bash
run="$HOME/sentry_ws/log/navigation-parameters-20261216"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=193
packages="pb_nav2_plugins pb_omni_pid_pursuit_controller pb2025_nav_bringup fake_vel_transform"
colcon --log-base "$run/colcon" build --base-paths $packages --packages-select $packages --build-base "$run/clean-build" --install-base "$run/clean-install" --executor sequential --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
source "$run/clean-install/local_setup.bash"
for profile in nav2_params_rmsim nav2_params nav2_params_fast_3p0
do
  python3 pb2025_nav_bringup/test/verify_navigation_profile.py "$run/clean-install" "$run/check-$profile" "$profile.yaml"
done
```

原两份配置只核对插件激活和基本规划。候选从运行节点回读速度参数，并在 1.5 m 和 20 m 合成路径上验证平滑器后的输出、巡航和停车误差，以及取消后停车、近障确认和过期、受阻目标调整、清障后恢复原目标、窄通道、封路和目标周围无可用位置。合成运动只是速度积分，不是轮地动力学或实车验收。

## 版本管理

本轮主仓库、导航仓库及 pb_omni_pid_pursuit_controller 子模块分别保留 `codex/navigation-parameters-20261216-base`，工作分支是 `codex/navigation-parameters-20261216`。本次未安装到原运行目录。需要恢复源码时，在上述三个仓库确认无新增冲突后，先切换主仓库，再依次切换导航仓库和该控制器子模块到同名基线分支，pb_nav2_plugins 保持 f1eca50 不变。不要递归重置整个工作区。日志和依赖基线的增量备份保存在上述 run 目录。

## 2026-12-24 至 2027-01-01 RMSim 导航栈实车校准与统一融合

在 2026-12-16 比赛导航参数基线上，结合实车轮速/舵角/里程计录波完成 RMSim 导航栈实车响应校准，并已全量统一合入通用默认参数 `nav2_params_rmsim.yaml` 与通用启动入口 `rm_navigation_reality_launch.py`（保持 `4.5 m/s` 上限、不加人工引导线、不额外限速）：

- **实车响应标定与分离建模**：基于 `motion.csv` 轮速/舵角/里程计对齐拟合，实车过弯舵向等效滞后约 `30 ms`、驱动轮速响应约 `150–190 ms`。在 `PredictivePursuit` 中拆分为 `servoStep` 双滞后模型（`command_response_s: 0.16`、`steer_response_s: 0.035`、`drive_response_s: 0.185`、`steer_rate_rad_s: 9.5`，舵向按 mod π 最短转角、反向切轮速符号），并在滚动候选评分中加入基于障碍栅格边界的软净空惩罚（`clearance_cost: 85.0`），提前拉大过弯净空而不改变硬扫掠碰撞阈值。
- **贴桩脱困恢复（`ClearanceRecovery` + `ClearanceDeparture`）**：仅当车已停稳（`≥ 0.50 s`、`v ≤ 0.13 m/s`）、硬包络（`nominal = 0.30 m`）未侵入任何 254/255 栅格且存在净空严格单调递增至 `≥ c.radius + 0.175 m` 的直线脱离走廊时，才以最高 `0.23 m/s` 缓慢脱离；未知栅格 `255` 永不豁免，中途超限/失速/卡顿（`dt > 0.12 s`）即锁死零速。同时修复了外接正 16 边形经 `margin` 半平面外扩后顶点半径（`0.3324 m`）超出欧氏豁免上界（`0.3260 m`）导致的分离中途误阻断，以及非恢复态目标切换大 `dt` 误报问题。
- **通用分图红/蓝初始重定位与可选评估门控（`rm_navigation_reality_launch.py` / `amcl_initializer.py` / `field_alignment.py`）**：每张地图通过 `<world>.semantics.yaml`（`spawns.{red,blue}`、`default_team`）与可选 `<world>.starting_zones.json` 配置红/蓝两方初始重定位区域；`correlative_2d` 扫描匹配支持无外部评估节点时通过本地 `odom -> base_footprint` TF 自动检测底盘静止并完成三帧对齐和 AMCL 收敛，接入 `rm_slalom_assessment_launch.py` 时仍完整保留 `field/start_stationary` 与遥控器发车门控。
- **配套底盘修复（`chassis_controllers`）**：`lk_full_wheel_chassis_controller.cpp` 修正 4 轮编码器取模前 `int16_t` 溢出为 `int32_t`（4,232 帧实车回放越界由 `996 → 0`）。
- **验证结果**：
  - 隔离闭环（`ROS_LOCALHOST_ONLY=1`）：C++ 单测 `test_predictive` / `swept_footprint` 与 `verify_navigation_profile.py` 全部通过；校准后响应较旧基线快 `0.50 s`（`18.18 s` vs `18.68 s`，峰值 `4.03 m/s`，最小净空 `0.452 m`，0 HOLD、0 自交）；`gap = 0.309 / 0.314 m` 完整触发 `SEPARATE -> SEPARATE complete` 并跑完全程，`0.282 / 0.298 m` 严格拒绝分离，动态障碍墙/中止/丢里程计/撤档全部通过。
  - 实车连续 3 趟全程验证（`20261224_012306`、`023322`、`024151`）：34 航点全部一次通过，无擦桩、未触发贴桩恢复；轮速起步至进入终点 `0.30 m` 约 `18.09–18.45 s`（至 Nav2 `Reached the goal!` `0.08 m` 约 `19.40–19.87 s`），峰值速度 `3.94–4.03 m/s`，终点误差 `0.059–0.097 m`，四桩最小中心净空 `0.362–0.533 m`。

## 2027-01-02 实车配置清理、分图目录管理与一键存图

- **清理冗余实车 Nav2 参数**：删除不再使用的 4 份历史配置（`nav2_params.yaml`、`nav2_params_fast_3p0.yaml`、`nav2_params_slalom.yaml`、`nav2_params_rmsim_smooth.yaml`），`config/reality/` 收口为通用默认 `nav2_params_rmsim.yaml` 与绕桩测评专用 `nav2_params_field.yaml`；同步更新 `localization_launch.py` 默认路径与 `verify_navigation_profile.py` 白名单。
- **地图按独立目录管理（`map/reality/<world>/`）**：将实车地图及其 `.semantics.yaml`、`.starting_zones.json` 归拢到各自文件夹，更新 `rm_navigation_reality_launch.py`、`rm_slalom_assessment_launch.py`、`run_slalom_assessment.py` 与 `.gitignore`（优先按文件夹解析，兼容短文件名与旧平铺路径）。
- **新增一键存图脚本**：新增 `pb2025_nav_bringup/scripts/save_reality_map.py`（`ros2 run pb2025_nav_bringup save_reality_map.py <world>`），建图后一键建目录、调用 `map_saver_cli`、生成按图边界钳位的红/蓝重定位模板（不覆盖已有文件）并自动同步 `install/` 软链；同步更新 `pb2025_sentry_nav/README.md` 说明与北极熊上游框架差异及完整实车建图/导航流程。
