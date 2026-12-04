// Copyright 2026

#ifndef ATS_SWERVE_MPC__ATS_SWERVE_MPC_NODE_HPP_
#define ATS_SWERVE_MPC__ATS_SWERVE_MPC_NODE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "ats_navigation_interfaces/msg/localization_status.hpp"
#include "ats_navigation_interfaces/msg/execution_command.hpp"
#include "ats_navigation_interfaces/msg/gimbal_yaw_status.hpp"
#include "ats_navigation_interfaces/msg/planner_status.hpp"
#include "ats_navigation_interfaces/msg/planning_map_snapshot.hpp"
#include "ats_swerve_mpc/emergency_stop_watchdog.hpp"
#include "ats_swerve_mpc/qp/control_cycle_snapshot.hpp"
#include "ats_swerve_mpc/qp/control_cycle_telemetry.hpp"
#include "ats_swerve_mpc/qp/ltv_qp_osqp_solver.hpp"
#include "ats_swerve_mpc/se2_mpc_controller.hpp"
#include "ats_swerve_mpc/trajectory_tracker.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "std_msgs/msg/bool.hpp"

/**
 * @brief ATS 四驱四转舵轮的 ROS 2 控制链唯一速度发布节点。
 * @details 节点接收世界系里程计、时间化 reference、ExecutionCommand、急停、定位与
 *          云台健康输入，在严格的 frame、freshness、lease 与急停门之后调用 iLQR，
 *          并通过唯一的 `/cmd_vel/autonomy_raw` publisher 输出车体系 `[vx,vy,wz]`。当
 *          `solver_mode=qp_shadow` 时，QP 只读取 iLQR 求解前冻结的快照记录诊断，
 *          不得改变 tracker、warm start、急停语义或任何 topic ownership。
 */
namespace ats_swerve_mpc {

class AtsSwerveMpcNode : public rclcpp::Node {
public:
  /** @brief 创建 ROS 控制节点、加载 iLQR/QP 参数并建立唯一速度发布者。 */
  explicit AtsSwerveMpcNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

private:
  /** @brief ExecutionCommand 在 Goal Manager 单一发布序列中的位置。 */
  struct CommandOrder {
    std::uint64_t incarnation{0};
    std::uint64_t sequence{0};
  };

  enum class RolloutSafetyLevel : int {
    kSafe = 0,
    kSlowdown = 1,
    kBrake = 2,
    kUnsafeStop = 3,
  };

  struct RolloutSafetyEvaluation {
    RolloutSafetyLevel level = RolloutSafetyLevel::kSafe;
    double speed_scale = 1.0;
    double min_footprint_clearance_m = std::numeric_limits<double>::infinity();
    bool pure_yaw_safe = false;
  };

  struct CommandHistorySample {
    double stamp_sec = 0.0;
    Control control = Control::Zero();
  };

  /** @brief 接收里程计并维护供控制 timer 读取的最新状态、时间与跳变证据。 */
  void onOdometry(const nav_msgs::msg::Odometry::SharedPtr message);
  /** @brief 兼容 legacy Path；ExecutionCommand 启用时该入口不得重新授权运动。 */
  void onPath(const nav_msgs::msg::Path::SharedPtr message);
  /** @brief 接收原子执行授权，校验 identity/gimbal/localization 后安装 reference 或急停。 */
  void onExecutionCommand(
      const ats_navigation_interfaces::msg::ExecutionCommand::SharedPtr message);
  void onPlannerStatus(
      const ats_navigation_interfaces::msg::PlannerStatus::SharedPtr message);
  void onMapReady(const std_msgs::msg::Bool::SharedPtr message);
  void onPlanningSnapshot(
      const ats_navigation_interfaces::msg::PlanningMapSnapshot::SharedPtr message);
  bool mapReadyFreshLocked() const;
  bool planningSnapshotUsableLocked(
      std::chrono::steady_clock::time_point now_steady,
      std::shared_ptr<const ats_navigation_interfaces::msg::PlanningMapSnapshot>
          *out_snapshot = nullptr,
      Eigen::Vector3d *out_snapshot_from_odom = nullptr) const;
  std::vector<EsdfCorridorSample> extractEsdfCorridorSamples(
      const ats_navigation_interfaces::msg::PlanningMapSnapshot &snapshot,
      const Eigen::Vector3d &snapshot_from_odom,
      const std::vector<State> &nominal_states,
      const std::vector<Se2Reference> &references) const;
  RolloutSafetyEvaluation evaluateRolloutFootprintSafety(
      const ats_navigation_interfaces::msg::PlanningMapSnapshot &snapshot,
      const Eigen::Vector3d &snapshot_from_odom,
      const std::vector<State> &rollout_states,
      double first_step_dt) const;
  State advanceStateThroughCommandDelay(const State &measured_state,
                                        double now_sec,
                                        double rotation_delay) const;
  bool solveSqpRti(
      const ControlCycleSnapshot &snapshot,
      const ats_navigation_interfaces::msg::PlanningMapSnapshot *map_snapshot,
      const Eigen::Vector3d &snapshot_from_odom,
      ControlCycleTelemetrySample &telemetry,
      Se2MpcResult &out_result,
      RolloutSafetyEvaluation &out_rollout_safety,
      bool prioritize_linear_velocity = false);
  /** @brief 执行 MODE_IDLE_SPIN 或开阔终目标停靠期的 50 Hz 360° 安全自旋与 XY 锚点保持。 */
  void runIdleSpinControlCycle(
      const State &current, const Control &measured_velocity,
      double actual_step_dt, std::chrono::steady_clock::time_point cycle_start,
      double target_wz, const std::optional<Eigen::Vector2d> &explicit_anchor,
      bool first_active_cycle);
  /** @brief 运行期动态更新速度/加速度/执行器限幅（适配裁判系统功率动态限幅）。 */
  rcl_interfaces::msg::SetParametersResult onSetParameters(
      const std::vector<rclcpp::Parameter> &parameters);
  /** @brief 在控制周期起点将已校验的运行期动力学参数应用到控制器。 */
  void applyPendingDynamicConfig();
  bool mapExecutionValidLocked(
      const ats_navigation_interfaces::msg::ExecutionCommand & command) const;
  /** @brief 处理 legacy emergency stop；false 不能越过结构化 ExecutionCommand 授权。 */
  void onEmergencyStop(const std_msgs::msg::Bool::SharedPtr message);
  /** @brief 接收定位状态并在非 TRACKING 或 epoch 切换时触发 fail-stop。 */
  void onLocalizationStatus(
      const ats_navigation_interfaces::msg::LocalizationStatus::SharedPtr
      message);
  /** @brief 接收云台 yaw 健康回执；与当前执行 lease 不匹配时立即停止。 */
  void onGimbalYawStatus(
      const ats_navigation_interfaces::msg::GimbalYawStatus::SharedPtr message);
  /** @brief 控制周期唯一入口：完整检查健康、求解 OSQP SQP-RTI 并唯一发布。 */
  void onControlTimer();
  /**
   * @brief 进入急停状态、清空 tracker/warm state 并通过既有唯一发布者发送零速度。
   * @param record_stop_stamp 为 false 时不更新 last_stop_stamp_（只用于同一定位 epoch 内
   *        地图 generation 被更新的 REFERENCE_READY 取代：旧 reference 已由 generation 相等
   *        门拒绝，不需要时间戳门；否则紧随其后的替换 EXECUTE 会被误判为"早于急停"）。
   * @param stop_command 本次停车由 ExecutionCommand STOP 触发时为其 (incarnation, sequence)，
   *        与停车戳一起记录；其它来源为空。
   */
  void engageFailStop(
    bool record_stop_stamp = true,
    std::optional<CommandOrder> stop_command = std::nullopt);
  /**
   * @brief 解析并安装 reference，建立 frame、deadline 和控制器 reset 契约。
   * @param keep_control_state 仅同一 goal、同一定位 epoch、同一 planner generation 内的
   *        换轨为 true：保留 last_control_ 与 iLQR warm start（下一拍 solve 照常左移一格），
   *        避免 max_a*dt 增量限幅把换轨第一拍压到约 0.1 m/s。默认 false：清零，与首次安装、
   *        急停后恢复、legacy Path 的既有行为一致。
   * @param command 携带该 reference 的 EXECUTE 序号。最近一次停车由同一 incarnation 中序号更小
   *        的 STOP 触发时，reference 戳等于停车戳也可安装（仿真时钟同一格）；严格更早仍拒绝。
   */
  bool installPath(
    const nav_msgs::msg::Path & message, bool keep_control_state = false,
    std::optional<CommandOrder> command = std::nullopt,
    const ats_navigation_interfaces::msg::ExecutionCommand * execution_command = nullptr);
  /** @brief 在 trajectory mutex 内判断换代宽限是否仍在进行（有 active 命令且未急停）。 */
  bool supersedeGraceActiveLocked(std::chrono::steady_clock::time_point now) const;
  /** @brief 在 trajectory mutex 内校验 active 命令：本 generation 有效，或处于换代宽限。 */
  bool activeExecutionValidLocked(std::chrono::steady_clock::time_point now) const;
  /** @brief 在 trajectory mutex 内校验 gimbal 回执的新鲜性和请求/反馈序列一致性。 */
  bool gimbalExecutionValidLocked(
    const ats_navigation_interfaces::msg::ExecutionCommand & command) const;
  /** @brief 发布确定性零速度并复位控制器内部状态，供所有失败/退出路径共用。 */
  void publishZeroCommandForFailure(const char * reason_zh);
  /** @brief 终点容差圆内把上一拍指令按 max_a*step_dt 降到零，降到零后走零速出口。 */
  void publishTerminalDecelerationCommand(double step_dt);
  /** @brief 终点区内把平面速度按 d / tau 等比缩小（保持方向，wz 不变）。 */
  static Control limitTerminalApproachSpeed(
    const Control & command, double goal_distance, double time_constant);
  /** @brief 校验里程计时效性与位姿跳变；仅返回 true 时状态才可进入本周期求解。 */
  bool odometryUsable(State & current, Control * measured_velocity = nullptr);
  /** @brief 检查动力学参数是否落在实车合理区间，并对越界项输出中文 ERROR/WARN。 */
  void validateDynamicsParameters(const Se2MpcConfig & config);
  /** @brief 输出车体/轮级饱和与 OSQP SQP-RTI 求解耗时的分级中文诊断日志。 */
  void reportSolverDiagnostics(const Se2MpcResult & result);
  /**
   * @brief 提交本次 OSQP SQP-RTI 周期的定长 telemetry，并拆分所有 deadline 根因。
   * @details 本函数只更新固定 128 槽数组及饱和计数，不进行 JSON、文件或阻塞 I/O；它不能
   *          改写控制指令、tracker、warm-start 或任何外部安全状态。
   */
  void finalizeControlTelemetry(
      ControlCycleTelemetrySample telemetry,
      std::chrono::steady_clock::time_point cycle_start);
  /** @brief 在非控制回调中复制固定 telemetry 环并返回 JSON，不产生文件或控制副作用。 */
  void dumpControlTelemetry(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  /** @brief 从 ROS 参数加载 SE(2) 物理约束和 MPC 权重，不改变 frame 语义。 */
  Se2MpcConfig loadConfig();
  /** @brief 从 ROS 参数加载有限路径搜索窗、偏差降速和时延补偿。 */
  TrajectoryTrackerConfig loadTrackerConfig();
  /** @brief 通过本节点唯一 publisher 将车体系 [vx,vy,wz] 转为 Twist。 */
  void publishCommand(const Control &command);
  /** @brief 发布仅用于可视化的预测/reference Path，不参与底盘控制所有权。 */
  void publishPath(
      const std::vector<State> &states,
      const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr &publisher) const;
  /** @brief 为终点误差和里程计跳变判据提供最短 yaw 角差。 */
  static double normalizeAngle(double angle);

  std::unique_ptr<Se2MpcController> controller_;
  TrajectoryTracker trajectory_tracker_;
  std::string odom_topic_;
  std::string trajectory_topic_;
  std::string execution_command_topic_;
  std::string planner_status_topic_;
  std::string map_ready_topic_;
  double map_ready_timeout_sec_ = 5.0;
  std::string planning_snapshot_topic_ = "/rog_map_adapter/planning_snapshot";
  bool require_planning_snapshot_ = false;
  double planning_snapshot_timeout_sec_ = 5.0;
  double footprint_length_ = 0.581;
  double footprint_width_ = 0.571;
  double footprint_safety_margin_ = 0.02;
  double idle_spin_min_clearance_ = 0.02;
  std::optional<Eigen::Vector2d> idle_spin_anchor_xy_;
  std::optional<Se2MpcConfig> pending_dynamic_config_;
  LtvQpEsdfConfig qp_esdf_config_{};
  bool rollout_safety_enabled_ = true;
  double rollout_immediate_stop_horizon_sec_ = 0.20;
  double rollout_brake_horizon_sec_ = 0.70;
  double rollout_slowdown_horizon_sec_ = 1.20;
  double rollout_slowdown_clearance_m_ = 0.05;
  double rollout_min_slowdown_scale_ = 0.45;
  double rollout_hard_stop_penetration_m_ = 0.06;
  double last_rollout_horizon_scale_ = 1.0;
  int qp_rti_iterations_ = 2;
  double qp_rti_second_pass_delta_threshold_ = 0.15;
  std::string command_topic_;
  std::string emergency_stop_topic_;
  std::string localization_status_topic_;
  std::string gimbal_status_topic_;
  std::string frame_id_;
  double control_rate_hz_ = 50.0;
  double fallback_path_dt_ = 0.1;
  double trajectory_timeout_ = 0.5;
  double emergency_stop_timeout_ = 0.5;
  double execution_command_timeout_ = 0.5;
  double execution_command_future_tolerance_sec_ = 0.05;
  double goal_position_tolerance_ = 0.08;
  double goal_yaw_tolerance_ = 0.15;
  double terminal_stop_speed_threshold_ = 0.2;
  double terminal_speed_window_sec_ = 0.1;
  // 终点区平面限速 |v| <= d / tau（d = 到终点的距离）：tau [s]，0 = 关闭；只在终点区半径 [m]
  // 内、且 reference 终点速度为零时生效（报告 5.1.10 第 1 项）。
  double terminal_approach_time_constant_ = 0.0;
  double terminal_approach_radius_ = 0.5;
  // 同一 epoch 内新 generation 就绪后，旧命令最多继续执行的时长 [s]；0 = 立即作废（报告 5.1.9 D）。
  double supersede_grace_sec_ = 0.0;
  bool publish_debug_paths_ = true;
  bool require_localization_status_ = false;
  bool require_gimbal_status_ = false;
  bool enforce_gimbal_lock_on_execution_ = true;
  double gimbal_status_timeout_ = 0.5;
  // 里程计允许的最大数据年龄 [s]，超时视为定位链路中断。
  double odometry_timeout_ = 0.25;
  // 单周期允许的最大位置跳变 [m]，超过判定为定位重定位/跳变。
  double odometry_jump_position_ = 0.5;
  // 单周期允许的最大航向跳变 [rad]，超过判定为定位跳变。
  double odometry_jump_yaw_ = 0.8;
  // 求解耗时告警阈值占控制周期的比例（0~1）。
  double solve_time_warn_ratio_ = 0.6;
  std::string solver_mode_ = "qp";
  LtvQpSolverSettings qp_solver_settings_;
  std::unique_ptr<LtvQpOsqpSolver> qp_solver_;
  LtvQpProblem qp_problem_buffer_;
  LtvQpWarmStart qp_warm_start_;
  bool qp_warm_start_valid_ = false;
  // 0 保持最近 128 槽诊断；正数时只导出同一 Execute/reference/map 身份的固定窗口。
  std::size_t telemetry_sampling_window_cycles_ = 0;
  // 计时环记录 OSQP SQP-RTI 周期统计，服务导出时复制，控制 timer 不做字符串序列化。
  ControlCycleTelemetryRing control_telemetry_;
  mutable std::mutex control_telemetry_mutex_;
  std::optional<std::chrono::steady_clock::time_point>
      previous_control_cycle_start_;
  std::uint64_t control_cycle_sequence_ = 0;
  // Safety leases keep their wall callback; numerical updates follow ROS time (or wall clock when non-sim).
  std::optional<rclcpp::Time> last_control_update_stamp_;
  std::optional<std::chrono::steady_clock::time_point> last_control_update_steady_;

  mutable std::mutex state_mutex_;
  State current_state_ = State::Zero();
  Control current_velocity_ = Control::Zero();
  bool has_odometry_ = false;
  // 最近一帧里程计的消息时间戳与本地接收时刻，用于超时与跳变检测。
  std::optional<rclcpp::Time> last_odometry_stamp_;
  std::optional<std::chrono::steady_clock::time_point> last_odometry_signal_;
  std::optional<State> previous_odometry_state_;
  bool odometry_jump_detected_ = false;
  mutable std::mutex trajectory_mutex_;
  std::string trajectory_frame_;
  rclcpp::Time trajectory_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_stop_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<CommandOrder> last_stop_command_;
  Control last_control_ = Control::Zero();
  double omni_diag_stall_sec_{0.0};
  double omni_diag_dither_rem_sec_{0.0};
  double omni_diag_dither_sign_{-1.0};
  double swerve_slope_stall_sec_{0.0};
  bool braking_from_idle_spin_{false};
  EmergencyStopWatchdog emergency_stop_watchdog_;
  bool emergency_stop_watchdog_enabled_ = true;
  bool execution_command_enabled_ = false;
  std::atomic<bool> emergency_stop_signal_received_{false};
  std::atomic<bool> fail_stop_engaged_{true};
  std::atomic<bool> localization_tracking_{false};
  std::optional<std::uint64_t> localization_epoch_;
  std::optional<std::chrono::steady_clock::time_point> last_execution_command_signal_;
  std::uint64_t last_execution_command_incarnation_{0};
  std::uint64_t last_execution_command_sequence_{0};
  // MINCO-local identity, independent of adapter publication/source generation.
  std::uint64_t planner_epoch_{0};
  std::uint64_t planner_generation_{0};
  std::uint64_t retired_planner_generation_{0};
  // Generation that held authority under the current/last ready lease.
  std::uint64_t ready_lease_generation_{0};
  std::int64_t planner_status_stamp_ns_{0};
  bool planner_generation_usable_{false};
  // 换代宽限截止时刻与被取代的 generation；只在宽限进行中有值。
  std::optional<std::chrono::steady_clock::time_point> supersede_deadline_;
  std::uint64_t supersede_old_generation_{0};
  bool map_ready_{false};
  std::optional<std::chrono::steady_clock::time_point> last_map_ready_signal_;
  std::shared_ptr<const ats_navigation_interfaces::msg::PlanningMapSnapshot>
      planning_snapshot_;
  bool planning_snapshot_ready_{false};
  std::optional<std::chrono::steady_clock::time_point>
      last_planning_snapshot_signal_;
  mutable std::mutex command_history_mutex_;
  std::deque<CommandHistorySample> command_delay_history_;
  std::optional<ats_navigation_interfaces::msg::ExecutionCommand>
      active_execution_command_;
  std::optional<ats_navigation_interfaces::msg::GimbalYawStatus> gimbal_status_;
  std::optional<std::chrono::steady_clock::time_point> last_gimbal_status_signal_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr trajectory_sub_;
  rclcpp::Subscription<ats_navigation_interfaces::msg::ExecutionCommand>::SharedPtr
      execution_command_sub_;
  rclcpp::Subscription<ats_navigation_interfaces::msg::PlannerStatus>::SharedPtr
      planner_status_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr map_ready_sub_;
  rclcpp::Subscription<
      ats_navigation_interfaces::msg::PlanningMapSnapshot>::SharedPtr
      planning_snapshot_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_;
  rclcpp::Subscription<ats_navigation_interfaces::msg::LocalizationStatus>::
      SharedPtr localization_status_sub_;
  rclcpp::Subscription<ats_navigation_interfaces::msg::GimbalYawStatus>::SharedPtr
      gimbal_status_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predicted_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr horizon_path_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
      control_telemetry_dump_service_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      param_callback_handle_;
};

} // namespace ats_swerve_mpc

#endif // ATS_SWERVE_MPC__ATS_SWERVE_MPC_NODE_HPP_
