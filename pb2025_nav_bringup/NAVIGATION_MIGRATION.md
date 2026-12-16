# 实机导航候选配置与回退

本次只修改 sentry_ws/src 中已有的包。在 `pb2025_nav_bringup/config/reality/nav2_params_rmsim.yaml` 保留一套独立候选，不更换原两份实机参数、服务或运行中的程序。候选以默认实机配置的速度限制为基准。此前独立的航向验证包不在依赖中。

## 行为和边界

- `pb_nav2_plugins` 的 ClearancePlanner 采用 Theta*、净空优化和整条路径复核，包括缓存路线。目标被占用或目标附近没有有效路线时，按照 RMSim 的环形搜索检查 0.50 m 范围内的可用端点，候选净空至少 0.36 m，验证连接不穿墙。调整后的路径不缓存。下一次规划会重新尝试原目标。日志会报告偏移距离，验收应单独核对原目标与实际路径端点。
- 常规路线及再规划失败后，尝试参照仿真的窄路分支，搜索阈值 0.31 m，路线和终点阈值分别是 0.33、0.30 m。它只放宽全局路线偏好。局部停车扫掠仍保留完整外接包络，即使全局规划成功，也可能拒绝继续移动。没有把受阻的真实起点直接挪到其他位置。
- `pb_omni_pid_pursuit_controller` 中增加可选的 PredictivePursuit。四步候选预测和五步路径修正，结合曲率、速度变化率、横向惯性、整车扫掠和终端制动。保留原 OmniPidPursuitController。候选不复制仿真高速下限、赛道专属策略和放宽车身碰撞检查的分支。速度上限沿用普通实机配置，碰撞包络、反应延时和加加速度均为待验证的工程假设。
- 保留本地及全局原有障碍层。额外的全局近障层只确认相邻的不同时间戳点云，超时清除。没有复制仿真的地形真值文件或场地专属外参。
- BackUpFreeSpace 选择可通行方向和距离，使用运动时的坐标变换。未知栅格、通道被占用、地图过期或取消时不会继续脱困。实机先前出现过的方向偏差有独立坐标单测。原有两份配置仍选择原生 BackUp。
- 候选保留上一版独立导航参考朝向及过期状态处理。没有修改实体转轴或共用执行控制器。不会把过期里程计补写成当前时间。既有数据的时延问题仍须独立复测。

## 隔离复测

在 `~/sentry_ws/src/pb2025_sentry_nav` 目录使用仅含 Humble 的构建环境，不加载原实机的 install。下列测试使用合成 TF、里程计、栅格与点云，并把所有速度输出改到测试命名空间。只使用空闲的本机隔离域，不启动整车。

```bash
source /opt/ros/humble/setup.bash
run="$HOME/sentry_ws/log/navigation-parity-20261216"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=193
packages="pb_nav2_plugins pb_omni_pid_pursuit_controller pb2025_nav_bringup fake_vel_transform"
colcon --log-base "$run/colcon" build --base-paths $packages --packages-select $packages --build-base "$run/clean-build" --install-base "$run/clean-install" --executor sequential --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
source "$run/clean-install/local_setup.bash"
for profile in nav2_params_rmsim nav2_params nav2_params_fast_3p0
do
  python3 pb2025_nav_bringup/test/verify_navigation_profile.py "$run/clean-install" "$run/check-$profile" "$profile.yaml"
done
```

原两份配置只核对插件激活和基本规划。候选额外测试合成平面运动、取消后停车、近障确认和过期、受阻目标调整、清障后恢复原目标、窄通道、封路和目标周围无可用位置。合成运动只是速度积分，不是轮地动力学或实车验收。

## 版本管理

主仓库、导航仓库及两个插件子模块分别保留 `codex/navigation-parity-20261216-base`，工作分支是 `codex/navigation-parity-20261216`。本次未安装到原运行目录。需要恢复源码时，在四个仓库确认无新增冲突后，先切换主仓库，再依次切换导航仓库和两个子模块到同名基线分支。不要递归重置整个工作区。日志和依赖基线的增量备份保存在上述 run 目录。
