# fake_vel_transform

本功能包启动时，Fake Velocity Transform 会创建一个 `fake_robot_base_frame` 的坐标系，其 x, y, z 与 `robot_base_frame` 的坐标系一致，但 yaw 固定指向正前方，然后将生成的该坐标系发布到 tf2。同时，Fake Velocity Transform 会订阅 `input_cmd_vel_topic` 话题，将接收到的速度指令转换到 `robot_base_frame` 坐标系下，并发布到 `output_cmd_vel_topic` 话题。

主要目的是用于适配 NAV2 局部路径规划器，当速度参考坐标系 `robot_base_frame` 变化剧烈时，如云台处于自旋扫描时，NAV2 局部路径规划器会将机器人的方向视为与当前路径规划方向一致，导致机器人无法正常运动。而使用 `fake_robot_base_frame` 可以规避这个问题，实现较稳定的轨迹跟踪效果。

Nav2 输入是没有时间戳的 Twist。本节点在收到有效速度时取 ROS 时钟，给转换后的 TwistStamped 打戳。同一回调在旋转和符号变换前读取平移方向，用于显示导航航向。这里用的是接收时刻，无法从 Twist 恢复规划器的生成时刻。

### 导航航向预览

`~/navigation_heading` 供 RViz 的 Pose 显示使用。位置为最新里程计位置，箭头表示在该里程计坐标系下的导航参考朝向。它不是测得的传感器姿态，不发布额外 TF，不控制执行器。原有速度话题与坐标转换不变。

- 来源为 RMSim 独立导航模式的 `navigation_follow.py` 和 `aim_sentry/navigation-follow.json`。速度来自转换前、与里程计坐标轴平行的虚拟坐标系，无需把转轴上的局部速度再次转换。旋转速度不参与平移方向计算。
- 首次有效平移从最新里程计朝向起步，跨越正负 π 时沿最短方向变化。平移速度过低时沿用上一个有效方向，静止启动时不生成方向。
- 使用 ROS 时钟以 100 Hz 生成预览。指令或里程计过期会停止发布，时钟回退或里程计坐标系切换后重新初始化。预览不放宽底盘的速度输入检查，也不把上次预览当作新观测。

## Published Topics

* `tf` (`tf2_msgs/msg/TFMessage`) - 与机器人可移动关节相对应的变换
* `output_cmd_vel_topic` (`geometry_msgs/msg/TwistStamped`) - 转换后的速度指令
* `~/navigation_heading` (`geometry_msgs/msg/PoseStamped`) - 里程计坐标系下的导航航向预览

## Subscribed Topics

* `input_cmd_vel_topic` (`geometry_msgs/msg/Twist`) - 机器人的速度指令
* `odom_topic` (`nav_msgs/msg/Odometry`) - 里程计数据
* `cmd_spin_topic` (`example_interfaces/msg/Float32`) - 控制底盘固定旋转速度，将会叠加到 `output_cmd_vel_topic` 中

## Parameters

* `publish_navigation_heading` (`bool`, default: `true`) - 启动时是否启用导航航向预览

* `odom_topic` (`string`, default: "odom") - 里程计话题。里程计的 child_frame_id 与 `robot_base_frame` 参数保持一致
* `robot_base_frame` (`string`, default: "gimbal_link") - 速度参考坐标系
* `fake_robot_base_frame` (`string`, default: "gimbal_link_fake") - 伪速度参考坐标系
* `cmd_spin_topic` (`string`, default: "cmd_spin") - 控制底盘固定旋转速度的话题
* `input_cmd_vel_topic` (`string`, default: "") - 输入速度指令的话题
* `output_cmd_vel_topic` (`string`, default: "") - 输出速度指令的话题。将原本基于 `fake_robot_base_frame` 的速度变换到 `robot_base_frame` 后发布
* `init_spin_speed` (`double`, default: 0.0) - 若没有接收 `cmd_spin_topic`，则使用该值作为固定旋转速度
