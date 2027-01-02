# pb2025_sentry_nav（UNNC-AIM 哨兵实车导航栈）

> **说明（2027-01-02 更新）**：本仓库 Fork 自深圳北理莫斯科大学北极熊战队 `SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav`，**沿用了其底层 3D 感知管线与 ROS 2 Nav2 组合节点框架，但定位初始化、全局规划、局部跟踪控制、地图管理与实车参数均已大幅改造为 UNNC-AIM 哨兵 RMSim 实车体系**。  
> 下文前半部分为**当前实车真正使用的架构与完整操作手册（建图 → 保存 → 配置红蓝重定位 → 启动导航）**；原北极熊上游 README 保留在文末仅作历史框架参考，**切勿直接照搬文末的旧版 `small_gicp` / 仿真命令**。

---

## UNNC-AIM 哨兵实车导航说明

### 1. 与北极熊（PolarBear）上游的关系与核心差异

我们**保留**了北极熊成熟稳定的底层框架与接口规范：
- **底层感知前置管线**：`livox_ros_driver2`（Mid-360）→ `point_lio`（3D 激光惯性里程计）→ `loam_interface` → `terrain_analysis` / `terrain_analysis_ext`（地面分割与障碍高度提取）→ `pointcloud_to_laserscan`（输出 2D `obstacle_scan`）→ 代价地图 `pb_nav2_costmap_2d::IntensityVoxelLayer`。
- **Nav2 组合节点骨架与 TF/话题约定**：`bringup_launch.py` / `navigation_launch.py` / `localization_launch.py` 及 `gimbal_yaw_fake`、`cloud_registered`、`obstacle_scan`、`cmd_vel_nav2_result` 约定。

在此框架之上，实车核心导航能力已**全面替换为队内 RMSim 体系**（`pb_nav2_plugins`、`pb_omni_pid_pursuit_controller` 已 Fork 为队内专属仓库独立维护，仅保留原包名）：

| 模块 | 北极熊上游原版 | 当前实车（`feat/rmsim-nav`）实际运行 |
| :--- | :--- | :--- |
| **冷启动重定位** | 3D `small_gicp_relocalization` | 2D `AMCL` + 自研 `correlative_2d` 起跑区扫描匹配（`amcl_initializer.py` + `starting_zone_localizer.py` + `field_alignment.py`） |
| **全局路径规划** | 原生 `ThetaStarPlanner` | `pb_nav2_plugins::ClearancePlanner`（Theta* + 净空优化 + 受阻终点环搜 + 窄路回退） |
| **局部跟踪控制** | `OmniPidPursuitController` | `pb_omni_pid_pursuit_controller::PredictivePursuit`（50 Hz，舵角 35 ms / 轮速 185 ms 双滞后模型 + 软净空惩罚 `clearance_cost: 85` + 贴障直线脱离恢复，上限 `4.5 m/s`） |
| **退障恢复行为** | 原生 `nav2_behaviors/BackUp` | `pb_nav2_behaviors/BackUpFreeSpace`（可通行方向安全退障） |
| **里程计与速度桥接** | 原版 `sensor_scan_generation` / `fake_vel_transform` | 新增 `independent_odometry` 独立高频里程计、`0.15 s` 航向预测与导航参考朝向发布 |
| **实车参数与地图管理** | 平铺 `nav2_params.yaml` + 平铺地图 | 统一默认参数 `config/reality/nav2_params_rmsim.yaml`；按**一图一文件夹** `map/reality/<world>/` 管理并配套一键存图脚本 |

> 注：仓库中保留的 `small_gicp_relocalization`、`pb_teleop_twist_joy`、`ign_sim_pointcloud_tool` 及仿真 launch 均为上游继承包，**实车默认不启动**。

---

### 2. 实车完整使用流程（建图 → 保存 → 配红蓝重定位 → 启动导航）

所有终端操作前先加载环境：
```bash
source /opt/ros/humble/setup.bash
source ~/sentry_ws/install/setup.bash
```

#### Step 1：启动 SLAM 建图
确保无其他导航进程在跑，启动实车建图模式（`slam:=True` 以起点 `(0, 0, 0)` 为零点，由 `point_lio` + `slam_toolbox` 异步在线 2D 建图）：
```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py   slam:=True use_robot_state_pub:=True
```
将遥控器拨至**左中（手操）**，缓慢推车遍历整个场地与拐角，在 RViz 中确认轮廓清晰无重影。

#### Step 2：一键保存完整地图目录（不要关闭建图终端，另开终端）
```bash
ros2 run pb2025_nav_bringup save_reality_map.py <world>
```
该脚本会自动完成全部收尾工作：
1. 创建目录 `pb2025_nav_bringup/map/reality/<world>/`；
2. 调用 `nav2_map_server map_saver_cli` 保存 `<world>.pgm` 与 `<world>.yaml`；
3. 按实际保存的地图边界，在同目录生成完备模板 `<world>.semantics.yaml` 和 `<world>.starting_zones.json`（默认保护已有文件不被覆盖，需强行重建模板可加 `--overwrite-templates`）；
4. 自动同步 `install/pb2025_nav_bringup/share/.../map/reality/<world>/` 软链接，**存完无需手动重编即可直接启动导航**。

常用可选参数：
- `--default-team {blue,red}`：设置默认阵营（默认 `blue`）；
- `--zone-half-x 2.0 --zone-half-y 2.0`：调整初始模板搜索区半宽（米，自动钳位在地图边界内）；
- `--skip-map-saver`：跳过保存栅格图，仅为已有 `.pgm`/`.yaml` 补齐模板并刷新软链。

#### Step 3：配置红/蓝方 2D 初始重定位与语义点
每张地图自成独立文件夹（同时向后兼容旧平铺路径与短文件名 `map.yaml` / `semantics.yaml` / `starting_zones.json`）：
```text
pb2025_nav_bringup/map/reality/<world>/
├── <world>.pgm                  # 2D 栅格图
├── <world>.yaml                 # 分辨率与原点元数据
├── <world>.semantics.yaml       # default_team、红/蓝 spawns (x,y,yaw,zone_half)、semantic_points
└── <world>.starting_zones.json  # 红/蓝精确多边形搜索区 (outer_m / holes_m)
```
生效优先级：
- **`correlative_2d` 搜索区域**：若存在 `<world>.starting_zones.json`（且 `.semantics.yaml` 指向或同目录自动命中），优先按 JSON 里对应阵营的 `outer_m` 多边形做 360° 粗精扫描匹配；否则退回用 `.semantics.yaml` 里 `spawns.{red,blue}` 的 `(x, y)` ± `(zone_half_x, zone_half_y)` 矩形框。
- **比赛提示**：正式对称赛场开启 `use_referee_color:=True` 时，请把 `<world>.starting_zones.json` 里 `blue` 与 `red` 的 `outer_m` 按各自半场出生区拆开，避免对称场地重定位锁到对面半场。
- 直接修改已有 `.semantics.yaml` / `.starting_zones.json` 内容立即生效（symlink 安装）；若是**手动新建**了地图目录/文件，执行一次 `cd ~/sentry_ws && colcon build --packages-select pb2025_nav_bringup --symlink-install` 刷新软链。

#### Step 4：启动实车自主导航
```bash
# 场地调试（不依赖裁判系统阵营话题，按 semantics.yaml 的 default_team 重定位）
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py   slam:=False world:=field_new use_robot_state_pub:=True use_referee_color:=False

# 正式比赛（接入裁判系统，自动按 /referee/parsed/common/self_color 选择红/蓝方重定位区域）
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py   slam:=False world:=field_new use_robot_state_pub:=True use_referee_color:=True
```
启动后保持车辆静止约 1 秒，`amcl_initializer.py` 会自动完成静止检测 → 三帧激光里程计对齐 → `correlative_2d` 匹配 → 下发 `/initialpose` 并确认 AMCL 收敛。

---

### 3. 现行配置、脚本与测评工具速查

- **实车 Nav2 参数（`pb2025_nav_bringup/config/reality/`）**：
  - `nav2_params_rmsim.yaml`：**通用实车默认配置**（直出 `/cmd_vel`）；
  - `nav2_params_field.yaml`：**四桩绕桩专项测评专用**（输出 `field/velocity_candidate`，经由评估节点做遥控器发车门控中继）；
  - `mid360_user_config.json`：Mid-360 雷达网络配置。
- **核心脚本（`pb2025_nav_bringup/scripts/`）**：
  - `amcl_initializer.py`、`starting_zone_localizer.py`、`field_alignment.py`：冷启动 2D 重定位三件套；
  - `save_reality_map.py`：建图后一键建目录、存图、生成模板与同步软链；
  - `run_slalom_assessment.py`：仅配合 `rm_slalom_assessment_launch.py` 与 `rmsim_motion_trace` 做四桩绕桩自动验收录波，常规比赛不运行。
- **整车联调与底盘/自瞄操作**：详见顶层工作区主手册 [../../README.md](../../README.md) 与导航迁移记录 [pb2025_nav_bringup/NAVIGATION_MIGRATION.md](./pb2025_nav_bringup/NAVIGATION_MIGRATION.md)。

---

## 附：原北极熊上游 README（历史参考）


[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://opensource.org/licenses/Apache-2.0)
[![Build and Test](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/actions/workflows/build_and_test.yml/badge.svg)](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/actions/workflows/build_and_test.yml)
[![pre-commit](https://img.shields.io/badge/pre--commit-enabled-brightgreen?logo=pre-commit)](https://github.com/pre-commit/pre-commit)

深圳北理莫斯科大学 北极熊战队 2025 赛季哨兵导航仿真/实车包

![PolarBear Logo](https://raw.githubusercontent.com/SMBU-PolarBear-Robotics-Team/.github/main/.docs/image/polarbear_logo_text.png)

[BiliBili: 谁说在家不能调车！？更适合新手宝宝的 RM 导航仿真](https://www.bilibili.com/video/BV12qcXeHETR)

https://github.com/user-attachments/assets/d9e778e0-fa43-40c2-96c2-e71eaf7737d4

https://github.com/user-attachments/assets/ae4c19a0-4c73-46a0-95bd-909734da2a42

## 1. Overview

本项目基于 [NAV2 导航框架](https://github.com/ros-navigation/navigation2) 并参考学习了 [autonomous_exploration_development_environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment/tree/humble) 的设计。

- 关于坐标变换：

    本项目大幅优化了坐标变换逻辑，考虑雷达原点 `lidar_odom` 与 底盘原点 `odom` 之间的隐式变换。

    mid360 倾斜侧放在底盘上，使用 [point_lio](https://github.com/SMBU-PolarBear-Robotics-Team/point_lio/tree/RM2025_SMBU_auto_sentry) 里程计，[small_gicp](https://github.com/SMBU-PolarBear-Robotics-Team/small_gicp_relocalization) 重定位，[loam_interface](./loam_interface/) 会将 point_lio 输出的 `/cloud_registered` 从 `lidar_odom` 系转换到 `odom` 系，[sensor_scan_generation](./sensor_scan_generation/) 将 `odom` 系的点云转换到 `front_mid360` 系，并发布变换 `odom -> chassis`。

    ![frames_2025_03_26](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/frames_2025_03_26.67xmq3djvx.webp)

- 关于路径规划：

    使用 NAV2 默认的 Global Planner 作为全局路径规划器，pb_omni_pid_pursuit_controller 作为路径跟踪器。

- namespace：

    为了后续拓展多机器人，本项目引入 namespace 的设计，与 ROS 相关的 node, topic, action 等都加入了 namespace 前缀。如需查看 tf tree，请使用命令 `ros2 run rqt_tf_tree rqt_tf_tree --ros-args -r /tf:=tf -r /tf_static:=tf_static -r  __ns:=/red_standard_robot1`

- LiDAR:

    Livox mid360 倾斜侧放在底盘上。

    注：仿真环境中，实际上 point pattern 为 velodyne 样式的机械式扫描。此外，由于仿真器中输出的 PointCloud 缺少部分 field，导致 point_lio 无法正常估计状态，故仿真器输出的点云经过 [ign_sim_pointcloud_tool](./ign_sim_pointcloud_tool/) 处理添加 `time` field。

- 文件结构

    ```plaintext
    .
    ├── fake_vel_transform                  # 虚拟速度参考坐标系，以应对云台扫描模式自旋，详见子仓库 README
    ├── ign_sim_pointcloud_tool             # 仿真器点云处理工具
    ├── livox_ros_driver2                   # Livox 驱动
    ├── loam_interface                      # point_lio 等里程计算法接口
    ├── pb_teleop_twist_joy                 # 手柄控制
    ├── pb2025_nav_bringup                  # 启动文件
    ├── pb2025_sentry_nav                   # 本仓库功能包描述文件
    ├── pb_omni_pid_pursuit_controller      # 路径跟踪控制器
    ├── point_lio                           # 里程计
    ├── pointcloud_to_laserscan             # 将 terrain_map 转换为 laserScan 类型以表示障碍物（仅 SLAM 模式启动）
    ├── sensor_scan_generation              # 点云相关坐标变换
    ├── small_gicp_relocalization           # 重定位
    ├── terrain_analysis                    # 距车体 4m 范围内地形分析，将障碍物离地高度写入 PointCloud intensity
    └── terrain_analysis_ext                # 车体 4m 范围外地形分析，将障碍物离地高度写入 PointCloud intensity
    ```

## 2. Quick Start

### 2.1 Option 1: Docker

#### 2.1.1 Setup Environment

- [Docker](https://docs.docker.com/engine/install/)

- 允许 Docker Container 访问宿主机 X11 显示

    ```bash
    xhost +local:docker
    ```

#### 2.1.2 Create Container

```bash
docker run -it --rm --name pb2025_sentry_nav \
  --network host \
  -e "DISPLAY=$DISPLAY" \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /dev:/dev \
  ghcr.io/smbu-polarbear-robotics-team/pb2025_sentry_nav:1.3.2
```

### 2.2 Option 2: Build From Source

#### 2.2.1 Setup Environment

- Ubuntu 22.04
- ROS: [Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- 配套仿真包（Option）：[rmu_gazebo_simulator](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator)
- Install [small_icp](https://github.com/koide3/small_gicp):

    ```bash
    sudo apt install -y libeigen3-dev libomp-dev

    git clone https://github.com/koide3/small_gicp.git
    cd small_gicp
    mkdir build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j
    sudo make install
    ```

#### 2.2.2 Create Workspace

```bash
mkdir -p ~/ros_ws
cd ~/ros_ws
```

```bash
git clone --recursive https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav.git src/pb2025_sentry_nav
```

下载先验点云:

先验点云用于 point_lio 和 small_gicp，由于点云文件体积较大，故不存储在 git 中，请前往 [FlowUs](https://flowus.cn/lihanchen/share/87f81771-fc0c-4e09-a768-db01f4c136f4?code=4PP1RS) 下载。

> 当前 point_lio with prior_pcd 在大场景的效果并不好，比不带先验点云更容易飘，待 Debug 优化

#### 2.2.3 Build

```bash
rosdep install -r --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y
```

```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

> [!NOTE]
> 推荐使用 --symlink-install 选项来构建你的工作空间，因为 pb2025_sentry_nav 广泛使用了 launch.py 文件和 YAML 文件。这个构建参数会为那些非编译的源文件使用符号链接，这意味着当你调整参数文件时，不需要反复重建，只需要重新启动即可。

### 2.3 Running

可使用以下命令启动，在 RViz 中使用 `Nav2 Goal` 插件发布目标点。

#### 2.3.1 仿真

单机器人：

导航模式：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
world:=rmuc_2025 \
slam:=False
```

建图模式：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py \
slam:=True
```

保存栅格地图：`ros2 run nav2_map_server map_saver_cli -f <YOUR_MAP_NAME>  --ros-args -r __ns:=/red_standard_robot1`

多机器人 (实验性功能) :

当前指定的初始位姿实际上是无效的。TODO: 加入 `map` -> `odom` 的变换和初始化

```bash
ros2 launch pb2025_nav_bringup rm_multi_navigation_simulation_launch.py \
world:=rmul_2024 \
robots:=" \
red_standard_robot1={x: 0.0, y: 0.0, yaw: 0.0}; \
blue_standard_robot1={x: 5.6, y: 1.4, yaw: 3.14}; \
"
```

#### 2.3.2 实车

建图模式：

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
slam:=True \
use_robot_state_pub:=True
```

保存栅格地图：`ros2 run nav2_map_server map_saver_cli -f <YOUR_MAP_NAME>  --ros-args -r __ns:=/red_standard_robot1`

导航模式：

注意修改 `world` 参数为实际地图的名称

```bash
ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
world:=<YOUR_WORLD_NAME> \
slam:=False \
use_robot_state_pub:=True
```

### 2.4 Launch Arguments

启动参数在仿真和实车中大部分是通用的。以下是所有启动参数表格的图例。

| 符号 | 含义                       |
| ---- | -------------------------- |
| 🤖    | 适用于实车           |
| 🖥️    | 适用于仿真                 |

| 可用性 | 参数 | 描述 | 类型  | 默认值 |
|-|-|-|-|-|
| 🤖 🖥️ | `namespace` | 顶级命名空间 | string | "red_standard_robot1" |
| 🤖🖥️ | `use_sim_time` | 如果为 True，则使用仿真（Gazebo）时钟 | bool | 仿真: True; 实车: False |
| 🤖 🖥️ | `slam` | 是否启用建图模式。如果为 True，则禁用 small_gicp 并发送静态 tf（map->odom）。然后自动保存 pcd 文件到 [./point_lio/PCD/](./point_lio/PCD/)| bool | False |
| 🤖 🖥️ | `world` | 在仿真模式，可用选项为 `rmul_2024` 或 `rmuc_2024` 或 `rmul_2025` 或 `rmuc_2025` | string | "rmuc_2025" |
|  |  | 在实车模式，`world` 参数名称与栅格地图和先验点云图的文件名称相同 | string | "" |
| 🤖 🖥️ | `map` | 要加载的地图文件的完整路径。默认路径自动基于 `world` 参数构建 | string | 仿真: [rmuc_2025.yaml](./pb2025_nav_bringup/map/simulation/rmuc_2025.yaml); 实车: 自动填充 |
| 🤖 🖥️ | `prior_pcd_file` | 要加载的先验 pcd 文件的完整路径。默认路径自动基于 `world` 参数构建 | string | 仿真: [rmuc_2025.pcd](./pb2025_nav_bringup//pcd/reality/); 实车: 自动填充 |
| 🤖 🖥️ | `params_file` | 用于所有启动节点的 ROS2 参数文件的完整路径 | string | 仿真: [nav2_params.yaml](./pb2025_nav_bringup/config/simulation/nav2_params.yaml); 实车: [nav2_params_rmsim.yaml](./pb2025_nav_bringup/config/reality/nav2_params_rmsim.yaml) |
| 🤖🖥️ | `rviz_config_file` | 要使用的 RViz 配置文件的完整路径 | string | [nav2_default_view.rviz](./pb2025_nav_bringup/rviz/nav2_default_view.rviz) |
| 🤖 🖥️ | `autostart` | 自动启动 nav2 栈 | bool | True |
| 🤖 🖥️ | `use_composition` | 是否使用 Composable Node 形式启动 | bool | True |
| 🤖 🖥️ | `use_respawn` | 如果节点崩溃，是否重新启动。本参数仅 `use_composition:=False` 时有效 | bool | False |
| 🤖🖥️ | `use_rviz` | 是否启动 RViz | bool | True |
| 🤖 | `use_robot_state_pub` | 是 是否使用 `robot_state_publisher` 发布机器人的 TF 信息 <br> 1. 在仿真中，由于支持的 Gazebo 仿真器已经发布了机器人的 TF 信息，因此不需要再次发布。 <br> 2. 在实车中，**推荐**使用独立的包发布机器人的 TF 信息。例如，`gimbal_yaw` 和 `gimbal_pitch` 关节位姿由串口模块 [standard_robot_pp_ros2](https://github.com/SMBU-PolarBear-Robotics-Team/standard_robot_pp_ros2) 提供，此时应将 `use_robot_state_pub` 设置为 False。 <br> 如果没有完整的机器人系统或仅测试导航模块（此仓库）时，可将 `use_robot_state_pub` 设置为 True。此时，导航模块将发布静态的机器人关节位姿数据以维护 TF 树。 <br> *注意：需额外克隆并编译 [pb2025_robot_description](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_robot_description.git)* | bool | False |

> [!TIP]
> 关于本项目更多细节与实车部署指南，请前往 [Wiki](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav/wiki)

### 2.5 手柄控制

默认情况下，PS4 手柄控制已开启。键位映射关系详见 [nav2_params.yaml](./pb2025_nav_bringup/config/simulation/nav2_params.yaml) 中的 `teleop_twist_joy_node` 部分。

![teleop_twist_joy.gif](https://raw.githubusercontent.com/LihanChen2004/picx-images-hosting/master/teleop_twist_joy.5j4aav3v3p.gif)
