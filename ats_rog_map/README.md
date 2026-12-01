# ats_rog_map

`ats_rog_map_node` 使用外部 `/localization`、`/registered_scan` 与 TF，不提供定位。滑窗中心取 `base_frame`，射线原点取 `sensor_frame`；底盘固定 MID360 的当前 frame 为 `gimbal_yaw_odom` 与 `front_mid360`（双 yaw 云台 `base_footprint` 解耦模式下为 `base_footprint`），底盘转动不意味着配准后的静态环境应随车旋转。

同一进程还运行规划地图所有者 `ats_rog_map_adapter`（`src/planning/`），直接读取 ROGMap 数值投影，融合 `terrain_analysis_ext` 和静态层，唯一发布 `/rog_map_adapter/planning_snapshot`。消息包含统一 `0.05 m` 分辨率的 occupancy、signed distance、梯度、来源 `source_generation`、`publication_sequence` 与 `localization_epoch`；`ready` 为持续续租的 steady-clock heartbeat。旧独立 adapter 包、projection service 及 `/rc_esdf/*` 均已移除。

## 核心能力（Waves 0–6B-2）

- **全链统一 `0.05 m` 分辨率与事件驱动局部 2D ESDF**：全局 `odom` 持久层为 `40 × 30 m`（`800 × 600`、`0.05 m`），`12 × 12 m` 为局部计算窗口；建图模式采用事件驱动（`/rog_map/odom_layer_updated`）局部 2D ESDF 投影（`compute_ms p95=20.55 ms`），且仅在存在订阅者时刷新 3D ESDF。
- **地面相对列与 `TUNNEL_FREE`**：`ground_column.cpp` / `ground_column_planes.cpp` 基于连通地面 `ground_z` 过滤高于 `robot_height + top_margin = 0.249 m` 的悬空顶板，已完整落地 `TUNNEL_FREE`（`odom_layer.tunnel_free_enabled: true`、`confirm_frames=2`）并在融合层抑制 `terrain_analysis_ext` 在顶板下及洞口误报；同时修复了中央高地路缘（`surface_max=0.052 m`、`max_ground_slope=0.50`）、颠簸带与斜坡列判据。
- **可视化零阻塞与 `unix_global_esdf` 风格距离场**：`/rog_map/{occ,inf_occ,unk,esdf}` 与 `/rog_map_adapter/viz/{planning_grid,esdf_cloud,clearance_contours}` 仅在有订阅者时编码，绝不作为规划数值源；`esdf_cloud` 输出 5 场零厚度彩虹距离点云（建图模式下由独立可视化线程异步生成持续累积的全局 ESDF，`esdf_viz_use_global_in_mapping: true`）。MuJoCo 的 `mujoco_navigation.rviz` 默认开启局部规划窗口、累计 `odom` 层与 5 场 ESDF 距离场，原生 3D 体素组默认关闭。
- **显式保存服务**：`/rog_map/save_map`（`SaveOdomMap.srv`）在建图运行且定位健康时对不可变快照施加一次三维 `map<-odom` 变换，输出 map 系 `.pgm`、`.yaml`、三维 `.pcd` 与 `.cells.pcd`（节点析构不保存）。

## 参数加载

正式实机参数来自根仓 `src/ats_sentry_bringup/params/node_params.yaml`；MuJoCo 按 launch 叠加极简 `rmuc_2025_navigation.yaml`（高程窗口）与 2027 场景 profile（高程底限与隧道走廊矩形）。独立 `ats_rog_map.launch.py` 默认按顺序加载：

- `params_file=config/rog_map_ground_planning_mujoco.yaml`；
- `planning_params_file=config/rog_map_ground_planning.yaml`；
- 显式 frame、topic、`use_sim_time` 等 launch 覆盖。

已清理移除旧 `rog_map.yaml` 等零引用私有配置，不要把旧 `map_config_file` 说明套到当前 ROS 参数加载链。三套 profile 统一车体长×宽 `0.581 × 0.571 m`、每边余量 `0.02 m`、车高门 `0.249 m`；配置同步不代表实车 H2/H3 净空已获证。

当前进度与双阶段实测见 [主报告第 0/5 节](../../../docs/调研/无先验地图钻洞高速导航优化调研报告.md) 与 [2027 最终测试方案](../../../docs/nav_acceptance/20261116_2027_final_test_plan.md)。
