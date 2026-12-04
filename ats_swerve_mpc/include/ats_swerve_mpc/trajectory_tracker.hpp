// Copyright 2026

#ifndef ATS_SWERVE_MPC__TRAJECTORY_TRACKER_HPP_
#define ATS_SWERVE_MPC__TRAJECTORY_TRACKER_HPP_

#include <algorithm>
#include <cstddef>
#include <optional>
#include <vector>

#include "ats_swerve_mpc/se2_mpc_controller.hpp"

namespace ats_swerve_mpc
{

struct TimedState
{
  double time = 0.0;
  State state = State::Zero();
  bool has_derivatives = false;
  Eigen::Vector2d world_velocity = Eigen::Vector2d::Zero();
  Eigen::Vector2d world_acceleration = Eigen::Vector2d::Zero();
  double yaw_rate = 0.0;
};

struct TrajectoryProjection
{
  bool valid = false;
  double time = 0.0;
  double cross_track_error = 0.0;
  std::size_t segment_index = 0;
};

struct TrajectoryTrackerConfig
{
  double backward_search_window = 0.20;
  double forward_search_window = 2.00;
  double cross_track_slowdown_start = 0.15;
  double cross_track_slowdown_end = 0.60;
  double min_progress_scale = 0.25;
  double command_latency_compensation = 0.01;
  // Set by the node from its existing goal position tolerance. Zero disables.
  double terminal_position_tolerance = 0.0;
  // In-place rotation blocks remain a forward barrier until yaw aligns within this tolerance.
  double stationary_yaw_tolerance = 0.15;
  // Maximum position radius around an intermediate in-place rotation start for handoff.
  double intermediate_rotation_handoff_tolerance = 0.03;
  // Angular velocity threshold below which an intermediate rotation block may exit.
  double intermediate_rotation_stop_wz_threshold = 0.35;
  // Minimum angular span [rad] for a stationary segment to be treated as an in-place rotation block.
  double min_rotation_span_rad = 0.05;
  // O2: consume analytical derivatives carried by ExecutionCommand when present.
  bool use_derivative_feedforward = true;
  // Optional first-order lag feedforward lead tau_u [s]: u_ff = v_ref + tau_u * a_ref.
  double feedforward_accel_lead_sec = 0.0;
};

class TrajectoryTracker
{
public:
  /** @brief 创建路径投影器；配置决定有限前后搜索窗和偏差降速曲线。 */
  explicit TrajectoryTracker(const TrajectoryTrackerConfig & config = TrajectoryTrackerConfig());

  /** @brief 替换投影/降速参数，并清除旧路径的进度记忆。 */
  void setConfig(const TrajectoryTrackerConfig & config);
  /** @brief 原子接管经过时间校验的轨迹点，并从路径起点重新投影。 */
  void setTrajectory(std::vector<TimedState> trajectory);
  /** @brief 删除当前 reference，令上层下一控制周期走确定性零速度。 */
  void clear();
  /** @brief 保留路径内容但清空单调进度，供重定位或新授权后重新捕获路径。 */
  void resetProgress();

  /** @brief 返回当前是否没有可供控制的 reference。 */
  bool empty() const { return trajectory_.empty(); }
  /** @brief 返回路径终点；调用者应先确认轨迹非空。 */
  const State & goal() const { return trajectory_.back().state; }
  /** @brief 返回路径的相对持续时间（秒），用于 reference 新鲜度 deadline。 */
  double duration() const { return trajectory_.back().time - trajectory_.front().time; }
  /** @brief 返回最后一个轨迹点的相对时间。 */
  double finalTime() const { return trajectory_.back().time; }
  /**
   * @brief 返回 reference 最后 window 秒内的平均平面速度（m/s），即终点速度；少于两点时为 0。
   * @details 只看最后一段不可靠：MINCO 停车轨迹的末两点可能只隔 1 cm 级时间，0.7 mm 的位移
   *          也会算出 > 0.05 m/s（报告 5.1.10，MuJoCo domain 188）。轨迹短于 window 时取全长。
   */
  double terminalSpeed(double window = 0.1) const
  {
    if (trajectory_.size() < 2) {
      return 0.0;
    }
    const auto & last = trajectory_.back();
    if (config_.use_derivative_feedforward && last.has_derivatives) {
      return last.world_velocity.norm();
    }
    // Compare timestamps against a timestamp boundary, not a rounded duration
    // against window. Otherwise 13.1 - 13.0 < 0.1 can pull a cruising segment
    // into a fully stopped tail and disable the terminal approach speed cap.
    const double begin = std::max(trajectory_.front().time, last.time - window);
    std::size_t index = trajectory_.size() - 2;
    while (index > 0 && trajectory_[index].time > begin) {
      --index;
    }
    const auto & earlier = trajectory_[index];
    const auto & next = trajectory_[index + 1];
    const double segment_dt = next.time - earlier.time;
    const double ratio = segment_dt > 0.0 ?
      std::clamp((begin - earlier.time) / segment_dt, 0.0, 1.0) : 0.0;
    const Eigen::Vector2d position = earlier.state.head<2>() +
      ratio * (next.state.head<2>() - earlier.state.head<2>());
    const double dt = last.time - begin;
    return dt > 1e-6 ? (last.state.head<2>() - position).norm() / dt : 0.0;
  }
  /** @brief 返回参考轨迹末端偏航角速度 [rad/s]；开阔自旋终目标时绝对值 > 0.25 rad/s。 */
  double terminalYawRate() const
  {
    if (trajectory_.size() < 2) {
      return 0.0;
    }
    const auto & last = trajectory_.back();
    if (config_.use_derivative_feedforward && last.has_derivatives) {
      return last.yaw_rate;
    }
    const auto & prev = trajectory_[trajectory_.size() - 2];
    const double dt = last.time - prev.time;
    if (dt <= 1e-6) {
      return 0.0;
    }
    return normalizeAngle(last.state(2) - prev.state(2)) / dt;
  }
  /** @brief 返回横向偏差降速允许的下限，供 deadline 保守放大。 */
  double minimumProgressScale() const { return config_.min_progress_scale; }
  /** @brief 返回预测域起点补偿的命令延迟 t_d（秒，已夹到非负），供旋转相位补偿共用。 */
  double commandLatencyCompensation() const { return config_.command_latency_compensation; }
  /** @brief 仅按二维位置投影，供无可靠 yaw 的调用方使用。 */
  TrajectoryProjection project(const Eigen::Vector2d & position);
  /** @brief 按完整 SE(2) 状态投影，结合 yaw 与当前角速度抑制路径交叉或旋转未刹停时的跳段。 */
  TrajectoryProjection project(const State & state, double current_wz = 0.0);
  /** @brief 计算从当前投影时刻到轨迹末端的剩余二维平动弧长，避免外移掉头回程轨迹在去程经过目标点时误触终点限速。 */
  double remainingTranslation(const TrajectoryProjection & projection) const;
  /** @brief 将横向误差转换为 [min_progress_scale,1] 的连续时间缩放。 */
  double progressScale(double cross_track_error) const;
  /** @brief 从投影时刻采样 horizon+1 个状态和车体系速度参考（支持外部安全减速尺度与首步 50Hz 步长）。 */
  std::vector<Se2Reference> buildHorizon(
    const TrajectoryProjection & projection, int horizon, double dt,
    double external_speed_scale = 1.0, double first_step_dt = -1.0) const;

private:
  /** @brief 投影入口的共用实现；按参数决定是否将 yaw 计入距离度量。 */
  TrajectoryProjection projectImpl(
    const Eigen::Vector2d & position, double yaw, bool use_yaw, double current_wz = 0.0);
  /** @brief 在受限时间窗内寻找最近线段，必要时禁止倒退或跨过未完成的原地转向段。 */
  TrajectoryProjection nearestProjection(
    const Eigen::Vector2d & position, double yaw, bool use_yaw, bool restrict_progress,
    std::optional<std::size_t> segment_begin = std::nullopt,
    std::optional<double> max_time_cap = std::nullopt) const;
  /** @brief 在相邻时间点间插值位置/yaw，并按步中点偏航精确生成 ZOH 车体系控制参考。 */
  bool sampleReference(double time, Se2Reference & reference, double step_dt = 0.0) const;
  /** @brief 统一 trajectory yaw 插值的最短角归一化。 */
  static double normalizeAngle(double angle);
  /** @brief 沿最短旋转方向插值 yaw，避免穿越 +/-pi 时反向大转。 */
  static double interpolateAngle(double from, double to, double ratio);

  TrajectoryTrackerConfig config_;
  std::vector<TimedState> trajectory_;
  bool has_progress_ = false;
  double last_progress_time_ = 0.0;
};

}  // namespace ats_swerve_mpc

#endif  // ATS_SWERVE_MPC__TRAJECTORY_TRACKER_HPP_
