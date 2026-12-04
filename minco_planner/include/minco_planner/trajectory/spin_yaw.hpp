// Copyright 2026

#ifndef MINCO_PLANNER__SPIN_YAW_HPP_
#define MINCO_PLANNER__SPIN_YAW_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "minco_planner/trajectory/reference_trajectory.hpp"
#include "minco_planner/trajectory/tunnel_yaw_alignment.hpp"

namespace minco_planner
{

struct SpinYawParams
{
  double rate = 3.0;           // 期望小陀螺自旋角速度 [rad/s]，ROS 右手系 +z（逆时针为正）。
  double min_rate = 1.0;       // 线速度优先分配下的最小保底自旋角速度 [rad/s]（0 = 极限高速可降旋至 0）。
  double min_clearance = 0.20; // 低于该矩形足迹净空 [m] 的点不自旋。
  double blend_rate_limit = 2.5;  // 退出自旋回到规划 yaw 时的最大角速度 [rad/s]。
  double initial_rate = 0.0;      // 起点已有的自旋角速度 [rad/s]；连续自旋的重规划传实测/承诺初速。
  double angular_accel = 2.0;     // 自旋角加速度上限 [rad/s^2]。
  double stop_before_narrow_m = 0.0;   // 非净空点前这么远（弧长 [m]）停止自旋并回到规划 yaw。
  double resume_after_narrow_m = 0.0;  // 离开非净空点这么远（弧长 [m]）后才重新自旋。
  double sample_period = 0.10;         // 终点停旋/对齐尾段的采样周期 [s]，与 terminal_yaw_sample_period 一致。
  bool align_terminal_yaw = true;      // 真正终目标（非开阔持续自旋时）需停旋并对齐 goal_yaw；滚动 partial 子目标仅平滑降旋不附加原地对角。
  bool keep_at_open_goal = false;      // 开阔终目标到达后保持小陀螺自旋，不提前停旋对角，与 MODE_IDLE_SPIN 无缝衔接。
  double stop_before_goal_m = 1.35;    // 需对角终目标前提前开始停旋的弧长 [m]，与减速段重叠而非到点后再原地停旋。
  double wheel_speed_limit = 0.0;      // 单轮线速度上限 [m/s]（<=0 关闭线速度优先自旋分配）。
  double wheel_radius_eff = 0.0;       // 轮心分布圆等效半径 hypot(x, y) [m]，用于相角无关轮速余量计算。
};

inline double wrapAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

// 在已停止平移的终点先将自旋角速度连续降至零，再以五次 smoothstep 对齐请求 yaw。
// 整段仍由调用者重做轮速缩放与 swept footprint 门禁，不绕过窄区旋转安全检查。
inline bool appendSpinTerminalGoal(
  ReferenceTrajectory & trajectory, double goal_yaw, double original_end_time,
  const SpinYawParams & params)
{
  const double sample_period =
    (std::isfinite(params.sample_period) && params.sample_period > 0.0)
      ? std::max(0.01, params.sample_period)
      : 0.10;
  const auto append_phase = [&](double duration, const auto & evaluate) {
      if (duration <= 1e-12) {
        return true;
      }
      const double count = std::max(2.0, std::ceil(duration / sample_period));
      if (!std::isfinite(count) || count > 10000.0) {
        return false;  // 非合理参数不允许产生无界尾段；调用者回退到原规划。
      }
      const ReferencePoint start = trajectory.points.back();
      for (std::size_t i = 1; i <= static_cast<std::size_t>(count); ++i) {
        const double u = static_cast<double>(i) / count;
        ReferencePoint point = start;
        point.t = start.t + duration * u;
        point.v = point.vx = point.vy = point.ax = point.ay = 0.0;
        evaluate(point, start, duration, u);
        trajectory.points.push_back(point);
      }
      return true;
    };
  const double braking_time = std::abs(trajectory.points.back().yaw_rate) / params.angular_accel;
  if (!append_phase(braking_time, [](auto & point, const auto & start, double duration, double u) {
      point.yaw = wrapAngle(start.yaw + start.yaw_rate * duration * (u - 0.5 * u * u));
      point.yaw_rate = start.yaw_rate * (1.0 - u);
    }))
  {
    return false;
  }
  if (params.align_terminal_yaw) {
    const double delta = wrapAngle(goal_yaw - trajectory.points.back().yaw);
    const double dist = std::abs(delta);
    if (dist > 1e-4) {
      const double sign = delta >= 0.0 ? 1.0 : -1.0;
      const double v_max = std::max(0.1, params.blend_rate_limit);
      const double a_eff = std::max(0.2, 0.85 * params.angular_accel);
      const double t_acc = std::min(v_max / a_eff, std::sqrt(dist / a_eff));
      const double v_peak = a_eff * t_acc;
      const double d_acc = 0.5 * a_eff * t_acc * t_acc;
      const double t_cruise = std::max(0.0, (dist - 2.0 * d_acc) / std::max(1e-6, v_peak));
      const double duration = 2.0 * t_acc + t_cruise;
      const double align_dt = std::min(sample_period, 0.05);
      const double count = std::max(2.0, std::ceil(duration / align_dt));
      if (!std::isfinite(count) || count > 10000.0) {
        return false;
      }
      const ReferencePoint start = trajectory.points.back();
      for (std::size_t i = 1; i <= static_cast<std::size_t>(count); ++i) {
        const double tau = duration * static_cast<double>(i) / count;
        double theta = 0.0;
        double omega = 0.0;
        if (tau <= t_acc) {
          theta = 0.5 * a_eff * tau * tau;
          omega = a_eff * tau;
        } else if (tau <= t_acc + t_cruise) {
          theta = d_acc + v_peak * (tau - t_acc);
          omega = v_peak;
        } else {
          const double rem = std::max(0.0, duration - tau);
          theta = dist - 0.5 * a_eff * rem * rem;
          omega = a_eff * rem;
        }
        ReferencePoint point = start;
        point.t = start.t + tau;
        point.v = point.vx = point.vy = point.ax = point.ay = 0.0;
        point.yaw = wrapAngle(start.yaw + sign * theta);
        point.yaw_rate = sign * omega;
        trajectory.points.push_back(point);
      }
    }
    trajectory.points.back().yaw = wrapAngle(goal_yaw);
  }
  trajectory.points.back().yaw_rate = 0.0;
  if (trajectory.points.back().t < original_end_time) {
    ReferencePoint hold = trajectory.points.back();
    hold.t = original_end_time;
    trajectory.points.push_back(hold);
  }
  return trajectory.valid();
}

/// 小陀螺 yaw 序列。足迹净空 > min_clearance 的点为"净空点"；某点可自旋当且仅当它是净空点、
/// 弧长前方 stop_before_narrow_m 内没有非净空点、后方 resume_after_narrow_m 内也没有。
/// 可自旋段内 yaw 以不超过 angular_accel 的角加速度加到 rate（逆时针）；其余点以不超过
/// blend_rate_limit 的角速度、angular_accel 的角加速度收敛回规划 yaw，收敛后严格跟随规划 yaw，
/// 所以窄段（隧道）内的 yaw 就是规划 yaw（含隧道轴线对齐），出窄段后再次自旋。
/// 平移部分的位置、时间不变；停止终点的原地尾段替换为减速与目标 yaw 收敛段，必要时延长。
/// 纯原地 yaw 参考不自旋。净空 NaN 按非净空处理。失败时原参考不变。
inline bool applySpinYaw(
  ReferenceTrajectory & trajectory,
  const SpinYawParams & params,
  const std::vector<TunnelSegment> * tunnels = nullptr,
  const TunnelYawParams * tunnel_params = nullptr)
{
  if (!trajectory.valid() || !std::isfinite(params.rate) || !(params.rate > 0.0) ||
    !std::isfinite(params.angular_accel) || !std::isfinite(params.blend_rate_limit))
  {
    return false;
  }
  ReferenceTrajectory candidate = trajectory;
  auto & points = candidate.points;
  const std::size_t n = points.size();
  const auto stopped = [](const ReferencePoint & p) {
      return std::abs(p.v) <= 1e-6 && std::hypot(p.vx, p.vy) <= 1e-6;
    };
  const ReferencePoint terminal = points.back();
  const bool terminal_stop = stopped(terminal);
  std::size_t terminal_begin = n - 1;
  if (terminal_stop) {
    while (terminal_begin > 0 && stopped(points[terminal_begin - 1]) &&
      std::hypot(points[terminal_begin - 1].x - terminal.x,
      points[terminal_begin - 1].y - terminal.y) <= 1e-6 &&
      std::abs(points[terminal_begin - 1].s - terminal.s) <= 1e-6)
    {
      --terminal_begin;
    }
  }
  if (terminal_stop && (terminal_begin == 0 || !(params.angular_accel > 0.0) ||
    !(params.blend_rate_limit > 0.0)))
  {
    return false;
  }
  // 终点附近极短平移微调（< 0.40 m 且初始未在自旋）在需对角模式下不凭空起旋，避免先背离目标角再反向回正。
  const double travel_distance = points[terminal_begin].s - points.front().s;
  std::vector<char> spin_ok(n, 0);
  double last_narrow_s = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < n; ++i) {
    const bool clear =
      std::isfinite(points[i].clearance) && points[i].clearance > params.min_clearance;
    if (!clear) {
      last_narrow_s = points[i].s;
    }
    spin_ok[i] = clear && points[i].s - last_narrow_s > std::max(0.0, params.resume_after_narrow_m);
  }
  double next_narrow_s = std::numeric_limits<double>::infinity();
  for (std::size_t k = n; k-- > 0;) {
    const bool clear =
      std::isfinite(points[k].clearance) && points[k].clearance > params.min_clearance;
    if (!clear) {
      next_narrow_s = points[k].s;
    }
    if (next_narrow_s - points[k].s <= std::max(0.0, params.stop_before_narrow_m)) {
      spin_ok[k] = 0;
    }
  }
  if (tunnels != nullptr && tunnel_params != nullptr && tunnel_params->enabled) {
    for (const auto & tunnel : *tunnels) {
      const double dyn_pre = computeDynamicPreAlignDistance(
        candidate, tunnel, points.front().yaw,
        std::max(std::abs(params.initial_rate), params.rate),
        *tunnel_params, params.blend_rate_limit, params.angular_accel);
      const double effective_pre = std::max(dyn_pre, std::max(0.0, params.stop_before_narrow_m));
      for (std::size_t i = 0; i < n; ++i) {
        if (classifyTunnelTraversalPhase(candidate, i, tunnel, effective_pre, *tunnel_params) !=
          TunnelTraversalPhase::kOpen)
        {
          spin_ok[i] = 0;
        }
      }
    }
  }
  // 开阔终目标保持小陀螺自旋（不提前停旋对角），与 GoalManager 的 MODE_IDLE_SPIN 无缝衔接；
  // 窄区/隧道/靠墙终目标（spin_ok[terminal_begin]==0）或未知前沿子目标仍严格停旋对齐。
  const bool keep_open_terminal_spin =
    terminal_stop && params.keep_at_open_goal && spin_ok[terminal_begin] != 0;
  if (terminal_stop && !keep_open_terminal_spin &&
    travel_distance < 0.40 && std::abs(params.initial_rate) <= 0.25)
  {
    return false;
  }
  if (terminal_stop && !keep_open_terminal_spin && params.align_terminal_yaw &&
    params.stop_before_goal_m > 0.0 && travel_distance > params.stop_before_goal_m)
  {
    const double goal_stop_s = points[terminal_begin].s - params.stop_before_goal_m;
    for (std::size_t i = 0; i <= terminal_begin; ++i) {
      if (points[i].s >= goal_stop_s) {
        spin_ok[i] = 0;
      }
    }
  }

  const double accel = std::max(0.0, params.angular_accel);
  const double blend = std::max(0.0, params.blend_rate_limit);
  const double min_spin = std::clamp(
    std::isfinite(params.min_rate) ? params.min_rate : 0.0, 0.0, params.rate);
  const bool use_wheel_headroom =
    std::isfinite(params.wheel_speed_limit) && params.wheel_speed_limit > 1e-6 &&
    std::isfinite(params.wheel_radius_eff) && params.wheel_radius_eff > 1e-6;
  const std::size_t spin_end = terminal_stop ? terminal_begin : n - 1;
  // 线速度优先自旋角速度分配：按相角无关轮速余量 (v_w_lim - v_i) / R_eff 设定目标自旋率，
  // 仅在 v_i + min_spin * R_eff > v_w_lim 时才留给下游轮速缩放，并做反向角加速度前瞻避免加速段突降。
  std::vector<double> target_rates(spin_end + 1, params.rate);
  if (use_wheel_headroom) {
    for (std::size_t i = 0; i <= spin_end; ++i) {
      if (!spin_ok[i]) {
        target_rates[i] = 0.0;
        continue;
      }
      const double linear_speed = std::hypot(points[i].vx, points[i].vy);
      const double avail_rate =
        std::max(0.0, (params.wheel_speed_limit - linear_speed) / params.wheel_radius_eff);
      target_rates[i] = std::clamp(avail_rate, min_spin, params.rate);
    }
    for (std::size_t k = spin_end; k > 0; --k) {
      if (spin_ok[k - 1] && spin_ok[k]) {
        const double dt = std::max(0.0, points[k].t - points[k - 1].t);
        target_rates[k - 1] = std::min(target_rates[k - 1], target_rates[k] + accel * dt);
      }
    }
  }

  const double initial = std::clamp(params.initial_rate, 0.0, params.rate);
  bool following = !(initial > 0.0);
  double yaw = wrapAngle(points.front().yaw);
  double rate = following ? points.front().yaw_rate : initial;
  points.front().yaw = yaw;
  if (!following) {
    points.front().yaw_rate = initial;
  }
  bool any_spin = false;
  for (std::size_t i = 1; i <= spin_end; ++i) {
    auto & point = points[i];
    const double dt = std::max(0.0, point.t - points[i - 1].t);
    const double dv = accel * dt;
    const double planned = point.yaw;
    if (spin_ok[i]) {
      following = false;
      rate = std::clamp(target_rates[i], std::max(0.0, rate - dv), std::min(params.rate, rate + dv));
      yaw += rate * dt;
      any_spin = true;
    } else if (following) {
      yaw = planned;
      rate = point.yaw_rate;
    } else {
      const double diff = wrapAngle(planned - yaw);
      const double desired = std::copysign(
        std::min(blend, std::sqrt(2.0 * accel * std::abs(diff))), diff);
      const double command = std::clamp(desired, rate - dv, rate + dv);
      const double step = command * dt;
      // 只有角度与角速度都能在一个加速度步长内接上规划 yaw 时才并回，否则允许小幅越过再折返，
      // 保证全程角加速度不超过 angular_accel。
      const bool reaches = std::abs(diff) < 1e-9 ||
        (step * diff >= 0.0 && std::abs(step) >= std::abs(diff));
      if (reaches && std::abs(command - point.yaw_rate) <= dv + 1e-12) {
        rate = point.yaw_rate;
        yaw = planned;
        following = true;
      } else {
        yaw += step;
        rate = command;
      }
    }
    yaw = wrapAngle(yaw);
    point.yaw = yaw;
    point.yaw_rate = rate;
  }
  if (!any_spin) {
    return false;
  }
  if (terminal_stop) {
    points.resize(terminal_begin + 1);
    if (!keep_open_terminal_spin) {
      if (!appendSpinTerminalGoal(candidate, terminal.yaw, terminal.t, params)) {
        return false;
      }
    }
  }
  trajectory = std::move(candidate);
  return true;
}

}  // namespace minco_planner

#endif  // MINCO_PLANNER__SPIN_YAW_HPP_
