# ats_sentry_nav

ATS 四驱四转舵轮哨兵的 ROS 2 Humble 导航仓库，覆盖定位、地图、规划和全向控制。
本仓位于工作区 `src/ats_sentry_nav`；实机入口与唯一正式参数文件在根仓 `src/ats_sentry_bringup`，
MuJoCo 仿真在 `src/sim/ats_mujoco_sim`。

导航目标统一进入 ATS action `/ats_navigate_to_pose`。运行链路不启动 Nav2 的 server、costmap 和 BT navigator。
ROGMap 只做环境表示，不做定位；位姿来自 `/localization`。

## 包职责

| 包 | 职责 |
| :--- | :--- |
| `livox_ros_driver2` | Livox雷达驱动；SDK2由CMake查找，安装方法见根README，不能由源码拉取推导依赖已安装。 |
| `point_lio` | 雷达惯性里程计，输出 `cloud_registered` 与 `aft_mapped_to_init`。 |
| `loam_interface` | 把 Point-LIO 输出整理成 `/registered_scan` 与 `/lidar_odometry`。 |
| `sensor_scan_generation` | 由 `/lidar_odometry` 和 `/registered_scan` 生成 `/odometry`、`/sensor_scan` 与相关 TF。 |
| `small_gicp_relocalization` | GICP发布重定位观测，`localization_fusion_node`拥有`/localization`、`/localization/status`与`map -> odom`；small_gicp头文件须由构建环境提供，见根README依赖说明。 |
| `terrain_analysis` / `terrain_analysis_ext` | 地形分析。`terrain_analysis_ext` 输出 `/traversability_grid` 等栅格，供 adapter 融合；`terrain_analysis` 默认不启动。 |
| `ats_rog_map` | ROG-Map概率占据、膨胀、三维ESDF；同一进程内的`ats_rog_map_adapter`融合数值投影、terrain和静态层，唯一发布`/rog_map_adapter/planning_snapshot`；`/rog_map_adapter/viz/*`只作可视化，正式graph没有`/rc_esdf/*`。 |
| `ats_rog_map_interfaces` | 显式保存地图服务的 schema（`SaveOdomMap.srv`）。 |
| `ats_rc_esdf` | 二维 signed distance、gradient、unknown 与静态图融合的算法库，被 `ats_rog_map` 和 `minco_planner` 依赖，没有自己的节点。 |
| `ats_goal_manager` | `/ats_navigate_to_pose` action server、目标状态机、候选参考的提交复核、急停与 `ExecutionCommand` 执行授权。 |
| `minco_planner` | 统一混合 JPS/A* 图搜索、O2 滚动 MINCO S3（`bicubic` 距离场）、独立 yaw、实时 TF 雷达朝向、自适应连续扫掠矩形足迹门禁与局部修复，详见 [minco_planner/README.md](./minco_planner/README.md)。 |
| `ats_swerve_mpc` | 全向 SE(2) MPC（唯一 `OSQP v1.0.0` 零分配稀疏 SQP-RTI，`solver_mode: qp`），输出 `/cmd_vel/autonomy_raw`，详见 [ats_swerve_mpc/README.md](./ats_swerve_mpc/README.md)。 |
| `fake_vel_transform` | 云台 yaw 与底盘速度 frame 的兼容层（现行实机入口默认关闭，按需显式开启）。 |
| `sentry_chassis_vel_transform` | 底盘速度 frame 适配，独立仓库，由 `dependencies.repos` 导入，本仓目录默认为空。 |
| `ats_cmd_vel_arbiter` | 手动 `/cmd_vel` 与自主 `/cmd_vel/autonomy` 仲裁，唯一输出 `/cmd_vel/selected`。 |
| `ats_teleop_twist_joy` | 手柄遥控。 |
| `pointcloud_to_laserscan` | 点云转 LaserScan（保留兼容包；旧 `slam_launch.py` 已移除，现行建图使用 `slam:=true` + `ats_rog_map` `odom` 全局层）。 |
| `ats_navigation_interfaces` | 导航 action 与 msg（`NavigateToPose`、`PlannerGoal`、`PlannerStatus`、`ExecutionCommand`、`LocalizationStatus`、`PlanningMapStatus`、`PlanningMapSnapshot` 等）。 |
| `ats_nav_bringup` | 定位、导航和 RViz 的 launch（启动默认值统一收敛在 `config/launch_defaults.yaml`）、`static_map_publisher.py`（发布 `/map`）和 Mid360 用户配置。 |
| `ats_sentry_nav` | 聚合包，只有依赖声明。 |
| `third_party/osqp`、`third_party/qdldl` | OSQP 与 QDLDL 源码，由 `ats_swerve_mpc/CMakeLists.txt` 用 `add_subdirectory` 编译。`third_party/COLCON_IGNORE` 让 colcon 不把它们当独立包。 |

## 数据流

下面的 topic 名来自根仓 `src/ats_sentry_bringup/params/node_params.yaml` 与各节点源码。

```text
Livox 雷达 + IMU            /livox/lidar, /livox/imu
  -> point_lio              cloud_registered, aft_mapped_to_init
  -> loam_interface         /registered_scan, /lidar_odometry
  -> sensor_scan_generation /odometry, /sensor_scan, TF

定位   small_gicp_relocalization (/registered_scan + 先验 PCD) -> relocalization_observation
       localization_fusion (/odometry + observation) -> /localization, /localization/status, TF map -> odom

地图   terrain_analysis_ext (/lidar_odometry + /registered_scan) -> /traversability_grid 等
       ats_rog_map_node 进程：
         /ats_rog_map (/localization + /registered_scan) -> 进程内地面投影
         /ats_rog_map_adapter (ROGMap 投影 + terrain 栅格 + /map 静态图，用 ats_rc_esdf)
         -> /rog_map_adapter/{ready,status,planning_snapshot,generation}
            （RViz 视图 /rog_map_adapter/viz/{planning_grid,esdf_cloud,clearance_contours}，有订阅者才编码）

规划   /ats_navigate_to_pose -> ats_goal_manager -> /ats_goal_manager/planner_goal
       -> minco_planner (读 /rog_map_adapter/planning_snapshot) -> /minco/planning_status, /minco/reference_path_candidate
       -> ats_goal_manager 复核并提交 -> /minco/reference_path, /planner/execution_command, /planner/emergency_stop

控制   ats_swerve_mpc (/localization + /minco/reference_path + /planner/execution_command) -> /cmd_vel/autonomy_raw
       -> fake_vel_transform -> sentry_chassis_vel_transform -> /cmd_vel/autonomy   （两层按 launch 参数启用）
       -> ats_cmd_vel_arbiter (另有手动 /cmd_vel) -> /cmd_vel/selected
       -> standard_robot_pp_ros2 串口驱动 (cmd_vel_topic: /cmd_vel/selected) -> 底盘
```

补充：

- 目标在 `map` 系，规划与 ROGMap 在 `odom` 系（`ats_goal_manager` 的 `goal_frame`、`planning_frame`，`ats_rog_map` 的 `map_frame`）。
- 速度变换两层各由一个 launch 开关控制，MPC 输出 topic 随之变化，见“启动入口”一节的速度链表。
- 唯一权威：`/rog_map_adapter/planning_snapshot` 只由 adapter 发布（MINCO、goal manager、行为层都读它），`/cmd_vel/selected` 只由 arbiter 发布。
- 失去地图、定位、有效 reference、执行授权或 heartbeat 时，安全结果是确定性零速度；`/rog_map_adapter/ready` 是持续续租的 heartbeat，不是永久状态。
- `ats_rog_map_node`（含 `/ats_rog_map` 与 `/ats_rog_map_adapter` 两个节点）由根仓 `bringup.launch.py` 启动，不在本仓 `navigation_launch.py` 里。

## 构建

```bash
# 在当前工作区根目录执行
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y     # 首次
MAKEFLAGS=-j4 colcon build --base-paths src --parallel-workers 1 \
  --packages-up-to ats_sentry_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- 必须带 `--base-paths src`：工作区里的 `参考/` 有同名参考包，不能进入构建图。
- 显式带 `-DCMAKE_BUILD_TYPE=Release`，不要依赖各包的默认值。
- 整仓构建用根仓的 `./build.sh`（按机器内存与核数自动算并发，已带 Release）。单包用 `--packages-select <pkg>`。
- 与别人正在使用的 `build/`、`install/` 并行验证时，加 `--build-base`、`--install-base` 指向独立目录，不要在共享目录里构建。
- `sentry_chassis_vel_transform` 在独立仓库：`vcs import --skip-existing src < src/ats_sentry_nav/dependencies.repos`。
- 依赖：Ubuntu 22.04、ROS 2 Humble、Eigen3、PCL、yaml-cpp、glog、OpenMP、libunwind以及Livox SDK2、small_gicp；依赖来源和发现路径以CMake与根README为准，不假定源码树已包含完整依赖。

## 启动入口与常用参数

下面的参数名与默认值取自 launch 源码；以 `ros2 launch <pkg> <file> --show-args` 的输出为准。

### 实机：根仓 `ats_sentry_bringup`

```bash
ros2 launch ats_sentry_bringup real_robot_navigation.launch.py \
  world:=rmuc_2026 prior_pcd_file:=/绝对路径/rmuc_2026.pcd use_rviz:=true
```

`real_robot_navigation.launch.py` 的参数：

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `world` | `rmuc_2026` | 场地名，决定默认的先验 PCD 文件名。 |
| `prior_pcd_file` | `<ats_sentry_bringup>/pcd/<world>.pcd` | 先验 PCD，必须是同一场地、已在 map 系下。文件缺失时 `prior_pcd_preflight.launch.py` 拒绝启动，不会换用别的场地。 |
| `namespace` | 空 | 节点命名空间。 |
| `params_file` | `<ats_sentry_bringup>/params/node_params.yaml` | 唯一正式参数文件。 |
| `require_gimbal_status` | `True` | 是否要求云台状态（云台状态桥、Goal Manager、MPC 使用）。 |
| `launch_behavior` | `True` | `False` 时不启动行为节点，只调导航 action。 |
| `use_rviz` | `False` | 是否启动 RViz。 |
| `launch_fake_vel_transform` | `True` | 云台速度 frame 兼容层。 |
| `launch_chassis_vel_transform` | `True` | 底盘速度 frame 兼容层。 |
| `log_level` | `info` | 节点日志级别。 |

它把 `use_sim_time:=False`、`require_serial_link:=True`、`launch_small_gicp_relocalization:=True`、
`launch_localization_fusion:=True` 固定后转给 `bringup.launch.py`。`bringup.launch.py` 自己的
`launch_fake_vel_transform`、`launch_chassis_vel_transform` 默认值是 `False`，两个入口的默认不同，改动前先看 `--show-args`。

`bringup.launch.py` 的其他常用参数：`world`（默认 `rmuc_2025`）、`map`（默认 `<ats_sentry_bringup>/map/<world>.yaml`）、
`prior_pcd_file`、`use_sim_time`、`use_robot_state_pub`、`launch_joy_teleop`、`launch_rosbag_recorder`、
`launch_small_gicp_relocalization`、`launch_localization_fusion`、`launch_cmd_vel_arbiter`、`require_serial_link`、
`mpc_cmd_vel_topic`、`fake_vel_output_topic`、`chassis_vel_input_topic`、`chassis_vel_output_topic`、
`launch_lidar_static_tf` 及其外参 `lidar_static_tf_x/y/z/roll/pitch/yaw`、`rviz_config_file`、`use_respawn`、`log_level`。
它启动的内容：串口驱动（`use_robot_state_pub:=False` 时）、雷达静态 TF（`use_sim_time:=False` 且 `launch_lidar_static_tf` 为真时）、云台状态桥（`require_gimbal_status` 为真时）、`ats_rog_map_node`
（`/ats_rog_map` 与 `/ats_rog_map_adapter`）、本仓的 `rm_navigation_reality_launch.py`、行为节点、RViz、rosbag 录制。

根仓另有 `decision_vision_test.launch.py`、`record_rosbag_launch.py`、`rviz_launch.py`。

发送单个目标（会驱动车辆，只在受限低速区域、物理急停可用且操作员授权后执行）：

```bash
ros2 action send_goal --feedback /ats_navigate_to_pose \
  ats_navigation_interfaces/action/NavigateToPose \
  "{goal_pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, timeout: {sec: 60, nanosec: 0}}"
```

`timeout` 小于等于 0 时使用 Goal Manager 的服务端默认值。

### 仿真：MuJoCo

当前 2027 仿真默认有图模式（`slam:=false`，加载 `rmuc_2027.yaml` / `rmuc_2027.pcd`），通过正式 launch 入口启动并用 `/ats_navigate_to_pose` 或 `scripts/s3_mujoco_acceptance.py` 验证：

- 2027 直接启动：`ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py localization_source:=lio use_identified_odometry:=true`（无先验建图显式加 `slam:=true`）；
- 2027 路线与隧道验证：`python3 scripts/s3_mujoco_acceptance.py --profile rmuc_2027_tunnels --route tunnel_b_roundtrip --output <独立目录>`（默认加载 `rmuc_2027` 先验；无先验显式加 `--mapless`）。

当前最终入口见[2027 导航验证方案](../../docs/nav_acceptance/20261116_2027_final_test_plan.md)。手动启动与场景细节见 [src/sim/ats_mujoco_sim/README.md](../sim/ats_mujoco_sim/README.md)，
RViz 与窗口的使用规则见根仓 `AGENTS.md` 7.1。Gazebo 入口见 [src/sim/gazebo_simulator/README.md](../sim/gazebo_simulator/README.md)。

### 本仓 `ats_nav_bringup/launch`

| 文件 | 内容 |
| :--- | :--- |
| `rm_navigation_reality_launch.py` | 实机导航编排，被根 `bringup.launch.py` 包含。必填 `assets_dir`（根仓 `ats_sentry_bringup` 目录），`map`、`prior_pcd_file`、`params_file`、`rviz_config_file` 默认取自 `assets_dir` 下的 `map/<world>.yaml`、`pcd/<world>.pcd`、`params/node_params.yaml`、`rviz/sentry_default_view.rviz`；`world` 默认 `rmul`。另有 `launch_joy_teleop`、`launch_small_gicp_relocalization`、`launch_localization_fusion`、`launch_fake_vel_transform`、`launch_chassis_vel_transform`、`launch_cmd_vel_arbiter`、`require_serial_link`、`require_gimbal_status`、`use_respawn`、`use_robot_state_pub`、`use_rviz`、`log_level` 等。 |
| `bringup_launch.py` | 依次包含 `localization_launch.py` 与 `navigation_launch.py`。 |
| `localization_launch.py` | `static_map_publisher.py`（`/map`）、`point_lio`、`small_gicp_relocalization`、`localization_fusion`；关闭 GICP 时改发恒等的静态 `map -> odom`；默认值来自 `ats_nav_bringup/config/launch_defaults.yaml`。 |
| `navigation_launch.py` | `loam_interface`、`sensor_scan_generation`、`terrain_analysis_ext`、`fake_vel_transform`、`chassis_vel_transform`、`cmd_vel_arbiter`、`minco_planner`、`ats_goal_manager`、`ats_swerve_mpc`；`launch_terrain_analysis`（默认 `False`）控制 `terrain_analysis`；默认值来自 `config/launch_defaults.yaml`。 |
| `prior_pcd_preflight.launch.py` | 先验 PCD 预检；参数 `world`、`prior_pcd_file`、`launch_small_gicp_relocalization`。 |
| `joy_teleop_launch.py`、`rviz_launch.py`、`robot_state_publisher_launch.py` | 手柄、RViz、机器人模型。 |

> 旧 `slam_launch.py` 已清理移除；无先验建图统一通过 `slam:=true use_identified_odometry:=true` 经 `ats_rog_map` 全局 `odom` 层与 `/rog_map/save_map` 服务完成。

速度链随两个开关变化。根 `bringup.launch.py`、`rm_navigation_reality_launch.py` 和 `navigation_launch.py`
按下表推导 `mpc_cmd_vel_topic`、`fake_vel_output_topic`、`chassis_vel_input_topic`，`chassis_vel_output_topic` 固定为 `/cmd_vel/autonomy`：

| `launch_fake_vel_transform` | `launch_chassis_vel_transform` | 速度链 |
| :--- | :--- | :--- |
| 真 | 真 | MPC -> `/cmd_vel/autonomy_raw` -> fake -> `/cmd_vel/autonomy_gimbal` -> chassis -> `/cmd_vel/autonomy` |
| 真 | 假 | MPC -> `/cmd_vel/autonomy_raw` -> fake -> `/cmd_vel/autonomy` |
| 假 | 真 | MPC -> `/cmd_vel/autonomy_gimbal` -> chassis -> `/cmd_vel/autonomy` |
| 假 | 假 | MPC -> `/cmd_vel/autonomy` |

arbiter 订阅的自主输入 `autonomy_cmd_vel_topic` 默认是 `/cmd_vel/autonomy`。

### 各包独立 launch

`ros2 launch ats_rog_map ats_rog_map.launch.py`（地图与规划地图所有者一起，后者参数取 `planning_params_file`）、
`ats_swerve_mpc ats_swerve_mpc.launch.py` 可单独启动对应节点。包内的 `config/*.yaml`
（如 `ats_goal_manager/config`、`ats_swerve_mpc/config/*_reality.yaml`）不是正式入口的第二配置源，只在独立调试或测试时显式传入。

### Point-LIO 手动入口

```bash
ros2 launch point_lio point_lio.launch.py                       # 默认 rviz:=True，配置为 config/mid360.yaml
ros2 launch point_lio point_lio.launch.py rviz:=False \
  point_lio_cfg_dir:=/绝对路径/config/mid360.yaml
```

参数：`namespace`、`rviz`、`point_lio_cfg_dir`。`point_lio/config/` 已精简收敛为唯一的 `mid360.yaml`（移除零引用的其他雷达型号配置），RViz 配置是 `rviz_cfg/point_lio_replay.rviz`。这个 launch 不被任何实机或仿真入口包含；
正式运行的 Point-LIO 参数来自 `node_params.yaml` 的 `point_lio:` 段。Point-LIO 本身的说明见 [point_lio/README.md](./point_lio/README.md)。

## 参数

正式参数的唯一权威是根仓 `src/ats_sentry_bringup/params/node_params.yaml`。按节点段定位：

| 节点段 | 主要内容 |
| :--- | :--- |
| `livox_ros_driver2`、`point_lio`、`loam_interface`、`sensor_scan_generation` | 雷达与 IMU topic、frame、里程计输出。 |
| `small_gicp_relocalization`、`localization_fusion` | 重定位、融合、状态与 timeout。 |
| `terrain_analysis`、`terrain_analysis_ext` | 地形与可通行栅格。 |
| `ats_rog_map`、`ats_rog_map_adapter` | 地图尺寸、分辨率、概率、膨胀、进程内投影deadline、数值快照topic、ready/lease。 |
| `minco_planner` | JPS、MINCO、yaw、足迹、修复、输入输出 topic。 |
| `ats_goal_manager` | action、goal/planning frame、heartbeat、提交复核、执行授权。 |
| `ats_swerve_mpc` | SE2 模型、horizon、权重、约束、watchdog、输出 topic。 |
| `cmd_vel_arbiter` | 手动/自主/选中 topic、超时、串口链路检查。 |
| `fake_vel_transform`、`chassis_vel_transform`、`ats_teleop_twist_joy_node` | 速度 frame 兼容层与手柄映射。 |

接口 schema 以 `.msg`、`.srv`、`.action` 为准；行为树 XML、航点 CSV、地图图像和 PCD 是结构化资产，不放进参数 YAML。

现行统一权威口径（`src/ats_sentry_bringup/params/node_params.yaml`，全链统一 `0.05 m` 分辨率）：

| 项目 | 当前值 |
| --- | --- |
| 全链分辨率（ROGMap / `odom` 全局层 / terrain / planning） | 统一 `0.05 m`（`odom` 全局层 `40 × 30 m` = `800 × 600`） |
| 车体长×宽 / 每边余量 | `0.581×0.571 m` / `0.02 m` |
| ROG 车高门 / terrain 头顶门 | `0.242+0.007=0.249 m` / `0.249 m`（`TUNNEL_FREE` 默认开启，2 帧确认） |
| JPS 配置 / 隧道 yaw 与 spin | `search_algorithm=hybrid`、`jps_safe_distance=0.36`、`clearance_detour_ratio=1.5` / 均启用；首选搜索净空按全 yaw 半径约 `0.435592 m` 抬高 |
| MINCO 参考与最大速度 / 加速度 | `5 m/s` / `2.0 m/s²`（含 `max_lateral_acceleration=2.0`）；O2 滚动窗口 `10.0 m`、`bicubic` 距离场、`joint_time_budget_ms=8.0` |
| MPC 求解器与出口 | 唯一 `OSQP v1.0.0 SQP-RTI`（`solver_mode: qp`）；`max_vx/max_vy/max_wheel_speed=5 m/s`、`max_ax/ay/awz=2.0` |
| yaw / 角加速度 / 控制频率与预测窗口 | `3 rad/s` / `2 rad/s²` / 控制 `50 Hz`（按实测 `step_dt` 与预测步长 `20×0.13=2.60 s` 解耦） |
| 单轮时间缩放 | `wheel_speed_time_scaling_limit` 未启用；由 MPC 逐轮向量限速与旋转系加速度盒可行投影共同约束 |

`5 m/s` 是待实测的暂定上限，逐轮合成、制动、净空和曲率仍约束实际速度；`motor_max_rpm=1348.1359885` 是为当前轮速预算反算的暂定等效值，不能写成已测电机规格。MuJoCo MID360 为仿真时间 `10 Hz`、LIO IMU `200 Hz`，点数和 CPU 预算见 [仿真 README](../sim/ats_mujoco_sim/README.md)。

## 构建与验证

```bash
# 在当前工作区根目录执行
./build.sh --packages-select <pkg>
python3 scripts/validate_navigation_config.py          # 正式参数、launch 与 RViz 契约
ros2 launch <pkg> <file> --show-args
```

- 编译通过、topic 存在或 RViz 可见都不代替闭环验收；闭环通过 `rmuc_2027_mujoco.launch.py` 与 `scripts/s3_mujoco_acceptance.py` 执行，结果须包含独立终点真值、话题唯一所有权、`mujoco_geom_normal_v1` 独立物理接触评估与跟踪证据。

## 已知边界

- `PlannerCandidate.msg` 与 `ExecutionCommand` 的候选关联字段已在 schema 中定义；当前正式链通过 `ExecutionCommand` 绑定提交参考与 epoch/generation 门控。
- 足迹门禁已升级为自适应 Lipschitz 连续扫掠采样（`adaptive_lipschitz_swept_enabled=true`、`swept_min_corner_step_m=0.01 m`），仍属高精度离散采样判定，不代替物理实测。
- 实车动力学、制动、双 yaw 云台标定与 HIL 尚未验证；MuJoCo 参数和结果不能当作 ATS 实车实测。
- 最新 Wave 6B-2 已通过项与 Wave 6B-3 剩余收口见根仓 `AGENTS.md`、[主报告](../../docs/调研/无先验地图钻洞高速导航优化调研报告.md) 与 [2027 最终方案](../../docs/nav_acceptance/20261116_2027_final_test_plan.md)。

## 目录结构

```text
ats_sentry_nav/
├── ats_navigation_interfaces/    ats_rog_map_interfaces/
├── ats_rog_map/    ats_rc_esdf/
├── minco_planner/    ats_goal_manager/    ats_swerve_mpc/    ats_cmd_vel_arbiter/
├── ats_nav_bringup/    ats_sentry_nav/    ats_teleop_twist_joy/
├── point_lio/    loam_interface/    sensor_scan_generation/    small_gicp_relocalization/
├── terrain_analysis/    terrain_analysis_ext/    pointcloud_to_laserscan/    livox_ros_driver2/
├── fake_vel_transform/    sentry_chassis_vel_transform/   （后者来自 dependencies.repos）
├── third_party/    osqp/  qdldl/  COLCON_IGNORE
├── dependencies.repos    Dockerfile
└── README.md    README_en.md
```

## 致谢与许可证

| 项目 | 用途 | 上游 |
| :--- | :--- | :--- |
| Point-LIO | 雷达惯性里程计 | [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO) |
| ROG-Map | 概率占据、滑窗地图与 ESDF 核心 | [hku-mars/ROG-Map](https://github.com/hku-mars/ROG-Map) |
| GCOPTER / MINCO | MINCO S3 轨迹表示与优化基础 | [ZJU-FAST-Lab/GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER) |
| small_gicp | 点云配准与重定位 | [koide3/small_gicp](https://github.com/koide3/small_gicp) |
| Livox ROS Driver 2 | Livox 设备接入 | [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) |
| OSQP / QDLDL | `ats_swerve_mpc` 唯一 SQP-RTI QP 求解器 | [osqp/osqp](https://github.com/osqp/osqp)、[osqp/qdldl](https://github.com/osqp/qdldl) |
| pointcloud_to_laserscan | 点云转 LaserScan | [ros-perception/pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan) |

本仓聚合了不同来源与许可证的包：ATS 自研的大多数包为 Apache-2.0；`ats_rog_map` 为 `LGPL-3.0-or-later`
（归属见 `ats_rog_map/NOTICE`）；`point_lio`、`terrain_analysis`、`terrain_analysis_ext`、`pointcloud_to_laserscan` 为 BSD；
`livox_ros_driver2` 为 MIT；MINCO 归属见 `minco_planner/THIRD_PARTY_NOTICES.md`。最终以各包的 `package.xml`、`LICENSE`、`NOTICE` 和上游声明为准。
