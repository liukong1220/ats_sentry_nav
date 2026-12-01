# ats_swerve_mpc

ATS 四舵轮独立转向底盘的全向 SE(2) MPC 跟踪器。唯一正式求解器为 OSQP v1.0.0 零分配稀疏 SQP-RTI（`solver_mode: qp`）。

状态为世界系 `[x, y, yaw]`，控制为车体系 `[vx, vy, wz]`，以 `geometry_msgs/Twist` 发布到
`command_topic`（默认 `/cmd_vel/autonomy_raw`）。模型保留真实横移能力，不引入差速 ICR 或曲率约束。

## 跟踪与约束

输入为 Goal Manager 提交、带时间戳的 `/minco/reference_path`。实测位置投影到最近的可行轨迹段，
禁止进度回退，前向搜索窗口有界；横向误差大时压缩 horizon 进度，优先回到轨迹。位姿时间戳用于
插值和车体系前馈速度，短时 preview 补偿指令延迟。

每个 MPC 步同时约束：

- 车体速度与加速度：`max_vx`、`max_vy`、`max_wz`、`max_ax`、`max_ay`、`max_awz`；
- 逐轮约束：按 `wheel_base_x/y` 计算四个轮心，限制轮速 `max_wheel_speed`、轮加速度
  `max_wheel_acceleration` 和舵角速率 `max_steer_rate`。`max_wheel_speed` / `max_steer_rate`
  未显式设置时，由 `wheel_radius`、`motor_max_rpm`、`steer_max_rpm`、减速比和
  `actuator_redundancy` 换算。

急停、目标完成、缩放后的轨迹 deadline 均输出零速度；执行授权（`/planner/execution_command`）、
定位、地图 ready、无参考轨迹等情况同样输出零速度。

## 速度链

实机由 `lidar_mount_mode`（`gimbal` / `chassis`）与 `launch_defaults.yaml` 联动管理（`launch_fake_vel_transform` 默认 `False`，MCU 采用方案 A 直接消费底盘系 `[vx, vy, wz]`）：

```text
# real_robot_navigation.launch.py 默认（gimbal + base_footprint 解耦）：
ats_swerve_mpc -> /cmd_vel/autonomy_raw -> sentry_chassis_vel_transform -> /cmd_vel/autonomy
  -> cmd_vel_arbiter -> /cmd_vel/selected
# chassis 固定雷达模式（bringup.launch.py 默认）：
ats_swerve_mpc -> /cmd_vel/autonomy -> cmd_vel_arbiter -> /cmd_vel/selected
```

MuJoCo（2027 入口复用 `rmuc_2025_mujoco.launch.py` 的公共编排）启动 MPC，不启动 `fake_vel_transform` / `chassis_vel_transform`；`cmd_vel_arbiter` 直接订阅 `/cmd_vel/autonomy_raw` 并唯一发布 `/cmd_vel/selected`，`twist_to_motion_ctrl` 订阅后输出 `/motion_control`：

```bash
ros2 launch ats_mujoco_sim rmuc_2027_mujoco.launch.py localization_source:=lio use_identified_odometry:=true
```

## 当前速度口径与待验收项

正式根 profile（`src/ats_sentry_bringup/params/node_params.yaml`）的 `max_vx/max_vy/max_wheel_speed` 均为 `5.0 m/s`、`max_wz=3.0 rad/s`、`max_awz=2.0 rad/s²`，平移加速度 `max_ax/max_ay=2.0 m/s²`；`control_rate_hz=50.0` 与预测时域 `horizon=20`、`dt=0.13 s`（`2.60 s` 前瞻，覆盖 `5 m/s` 在 `2 m/s²` 下 `2.5 s` 完整制动时间，首步按 `50 Hz` 实测 `step_dt` 执行）解耦。平移叠加自旋时受旋转系加速度盒可行投影与逐轮合成速度约束，轴向上限不意味着对角线或旋转时可以超出轮速预算。

- 终端接近判定使用 `max(goal_position_error, remainingTranslation(projection))`（防止外移掉头去程经过目标附近时被终段限速锁死），并配合三轴 `kBrake` 与 rollout 减速联动收缩参考前瞻。
- 轮半径 `0.0425 m`；`motor_max_rpm=1348.1359885` 为结合冗余系数 `1.2` 反算的暂定等效参数，不是实测电机规格。`5 m/s` 是暂定能力上限，实车 `8–10 m/s` 等待测量后再定。
- 截至 Wave 6B-2 无窗口 2027 实测，B1/V1 真值峰值已达 `3.561 / 3.148 m/s`（`hd/qp=0/0`、`qp_backend p95=0.58–1.61 ms`、`contact=0`），`5 m/s` 上限与高速换轨仍未触发，实测口径见 [2027 方案](../../../docs/nav_acceptance/20261116_2027_final_test_plan.md)。

## OSQP v1.0.0 零分配稀疏 SQP-RTI

OSQP v1.0.0 源码位于 `../third_party/osqp`，以静态库链接。QDLDL v0.1.8
（commit `138fdac58b9cd1c4137ff1b99152c8108a6cff5b`）内置于 `../third_party/qdldl`，
由 `FETCHCONTENT_SOURCE_DIR_QDLDL` 指向该目录，配置时不再从 GitHub 拉取。

`solver_mode` 仅允许 `qp`（OSQP v1.0.0 SQP-RTI 唯一求解器；旧 `ilqr` 与 `qp_shadow` 已删除，未通过准入或触发碰撞门禁时确定性输出零速度 fail-stop，遥测 `schema_version=5`）：

- `Se2Model`：SE(2) 指数映射动力学（含一阶执行器滞后 `actuator_lag_tau_sec` 与命令延迟补偿 `actuator_delay_sec`）、解析 Jacobian 与 rollout；
- `ZeroSpeedGuard`：轮速接近零、方向未定义时禁止舵角线性化（带滞回），不会凭空生成原地舵角指令；
- `LtvQpBuilder`：围绕名义 rollout 构造固定稀疏模式 LTV-QP，包含 SE(2) 线性动力学、旋转系加速度约束、内接八边形轮速约束、线性化 ESDF 安全走廊、沿迹/横迹（Lag/Contouring）权重与 `O(1)` 归一化权重（`state=[2.4, 2.4, 1.5]`、`lag=2.0`、`contour=6.0`）；非线性四轮加速度/舵角速率约束由 `Se2MpcController::clampStepIncrement`（含旋转系加速度盒可行投影）精确投影与独立审计复核。

详细数学推导见 [求解器.md](求解器.md)。

## 构建与验证

```bash
# 在当前工作区根目录执行（本项目已移除包内测试目录，不使用 ctest/colcon test）
source /opt/ros/humble/setup.bash
./build.sh --packages-select ats_swerve_mpc
python3 scripts/validate_navigation_config.py
```

`FETCHCONTENT_SOURCE_DIR_QDLDL` 在本包 `CMakeLists.txt` 中被强制指向内置 QDLDL。
不要把它改回空值或 `build/` 下的 git 缓存，否则配置会再次访问 GitHub。

MuJoCo 最终闭环回归按 [2027 方案](../../../docs/nav_acceptance/20261116_2027_final_test_plan.md) 通过 `scripts/s3_mujoco_acceptance.py` 执行，独立报告真值误差、QP 求解延迟、`mujoco_geom_normal_v1` 物理接触与 `hd/qp` 计数。
