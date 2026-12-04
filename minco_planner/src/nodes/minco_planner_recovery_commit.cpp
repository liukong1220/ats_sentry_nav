// Copyright 2026

#include "minco_planner_node_helpers.hpp"

namespace minco_planner
{

using namespace node_detail;

void MincoPlannerNode::applyTerminalYawRelocationAndSidestep(
  const std::shared_ptr<const PlanningMapSnapshot> & map_snapshot,
  const nav_msgs::msg::OccupancyGrid & planning_grid,
  const std::shared_ptr<const ats_rc_esdf::RcTraversabilityEsdfProvider> & clearance_esdf,
  double active_goal_yaw, bool active_is_final_goal,
  ReferenceTrajectory & reference, FootprintSafetyResult & safety)
{
  // 终端原地转向重定位与全向侧移掉头：提前转向或侧移至开阔区掉头，所有候选均过同一足迹与洞口门禁。
  const double comfortable_rotation_clearance_m = terminal_rotation_comfortable_clearance_m_;
  const std::size_t relocation_tail_start = terminalCoincidentTailStart(reference);
  const bool unsafe_terminal_rotation = !safety.safe && (
    collisionsConfinedToTerminalApproach(
      reference, safety, terminal_yaw_relocation_params_.terminal_window_length) ||
    (relocation_tail_start == 0U && reference.points.size() >= 2U));
  const bool tight_terminal_rotation = active_is_final_goal && safety.safe &&
    hasTightInPlaceTerminalRotation(
      reference, terminal_rotation_tight_yaw_span_rad_, comfortable_rotation_clearance_m);
  if (terminal_yaw_relocation_enabled_ &&
    (unsafe_terminal_rotation || tight_terminal_rotation))
  {
    const auto minRotationClearanceOf = [](const ReferenceTrajectory & traj) {
      double min_rot = std::numeric_limits<double>::infinity();
      double min_all = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0U; i < traj.points.size(); ++i) {
        const auto & pt = traj.points[i];
        if (!std::isfinite(pt.clearance)) {
          continue;
        }
        min_all = std::min(min_all, pt.clearance);
        bool rotating = std::abs(pt.yaw_rate) > 0.10;
        if (!rotating && i + 1U < traj.points.size()) {
          const double dyaw = std::atan2(
            std::sin(traj.points[i + 1U].yaw - pt.yaw),
            std::cos(traj.points[i + 1U].yaw - pt.yaw));
          rotating = std::abs(dyaw) > 0.01;
        }
        if (!rotating && i > 0U) {
          const double dyaw = std::atan2(
            std::sin(pt.yaw - traj.points[i - 1U].yaw),
            std::cos(pt.yaw - traj.points[i - 1U].yaw));
          rotating = std::abs(dyaw) > 0.01;
        }
        if (rotating) {
          min_rot = std::min(min_rot, pt.clearance);
        }
      }
      const double result = std::isfinite(min_rot) ? min_rot : min_all;
      return std::isfinite(result) ? result : -std::numeric_limits<double>::infinity();
    };

    const std::size_t tail_start = relocation_tail_start;
    const std::size_t window_start = std::min(
      tail_start,
      terminalApproachWindowStart(
        reference, terminal_yaw_relocation_params_.terminal_window_length));
    const std::size_t original_collisions = safety.collisions.size();
    const double original_min_clearance = safety.safe ?
      minRotationClearanceOf(reference) : -std::numeric_limits<double>::infinity();
    const std::vector<std::size_t> candidates = tail_start > 0U ?
      terminalYawRelocationCandidates(
        reference, static_cast<std::size_t>(terminal_yaw_relocation_max_candidates_)) :
      std::vector<std::size_t>{};
    std::ostringstream candidate_list;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
      if (i != 0U) {
        candidate_list << ',';
      }
      candidate_list << candidates[i];
    }
    std::size_t first_conflict = 0;
    std::size_t last_conflict = 0;
    if (!safety.collisions.empty()) {
      first_conflict = safety.collisions.front().trajectory_index;
      last_conflict = first_conflict;
      for (const CollisionSample & collision : safety.collisions) {
        first_conflict = std::min(first_conflict, collision.trajectory_index);
        last_conflict = std::max(last_conflict, collision.trajectory_index);
      }
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms_,
      "【终端航向重定位】尝试：tail_start=%zu window_start=%zu candidates=[%s] "
      "conflict_span=[%zu,%zu] collisions=%zu tight=%d min_clearance=%.3f.",
      tail_start, window_start, candidate_list.str().c_str(), first_conflict, last_conflict,
      original_collisions, tight_terminal_rotation ? 1 : 0,
      std::isfinite(original_min_clearance) ? original_min_clearance : -1.0);
    std::size_t built = 0;
    std::ostringstream rejected;
    std::optional<ReferenceTrajectory> best_candidate;
    FootprintSafetyResult best_safety;
    double best_clearance = original_min_clearance;
    std::size_t best_rotation_index = 0U;
    bool best_is_sidestep = false;
    double best_turn_x = 0.0;
    double best_turn_y = 0.0;

    auto evaluateCandidate = [&](ReferenceTrajectory & candidate, const std::string & label,
      FootprintSafetyResult & out_safety, double & out_clearance) -> bool {
      candidate.header.stamp = now();
      applyWheelSpeedTimeScaling(candidate, wheel_speed_time_scaling_params_);
      // 只补净空标注,绝不调用 planYaw:planYaw 会在末点再追加一段原地转向,
      // 把刚刚移开的问题原样搬回来。
      annotateClearance(candidate, *map_snapshot);
      out_safety = safety_checker_.check(candidate, planning_grid, clearance_esdf.get());
      if (!out_safety.safe) {
        rejected << label << ":footprint;";
        return false;
      }
      if (tunnel_yaw_params_.enabled && clearance_esdf) {
        auto candidate_center = candidate;
        annotatePositionClearance(candidate_center, *map_snapshot);
        auto candidate_tunnels = detectTunnelSegments(
          candidate_center, *clearance_esdf, tunnel_yaw_params_);
        resolveTerminalTunnelGoalAlignment(
          candidate_tunnels, candidate_center, active_goal_yaw,
          active_is_final_goal, tunnel_yaw_params_);
        if (!forwardTunnelEntriesAligned(candidate, candidate_tunnels, tunnel_yaw_params_)) {
          rejected << label << ":tunnel_align;";
          return false;
        }
      }
      out_clearance = minRotationClearanceOf(candidate);
      return true;
    };

    for (const std::size_t rotation_index : candidates) {
      ReferenceTrajectory candidate;
      if (!relocateTerminalYawRotation(
          reference, active_goal_yaw, rotation_index, terminal_yaw_relocation_params_, &candidate))
      {
        rejected << rotation_index << ":build_failed;";
        continue;
      }
      ++built;
      FootprintSafetyResult candidate_safety;
      double candidate_clearance = -std::numeric_limits<double>::infinity();
      if (!evaluateCandidate(
          candidate, std::to_string(rotation_index), candidate_safety, candidate_clearance))
      {
        continue;
      }
      if (!best_candidate || candidate_clearance > best_clearance) {
        best_candidate = std::move(candidate);
        best_safety = std::move(candidate_safety);
        best_clearance = candidate_clearance;
        best_rotation_index = rotation_index;
        best_is_sidestep = false;
      }
      if (best_clearance >= comfortable_rotation_clearance_m) {
        break;
      }
    }

    // 沿路径重定位全部失败或净空仍不足 comfortable_rotation_clearance_m 时，搜索附近开阔 ESDF 点进行全向侧移掉头。
    // 若终点位于窄通道内（如贴壁掉头或进洞反转），额外尝试在起点静止/低速附近（anchor=0）先侧移掉头再沿原安全轨迹进洞。
    if ((!best_candidate || best_clearance < comfortable_rotation_clearance_m) &&
        clearance_esdf && clearance_esdf->available() && !reference.points.empty())
    {
      std::vector<std::size_t> anchor_indices;
      if (tail_start == 0U ||
          (reference.points[tail_start].s <= 0.60 && reference.points.front().v <= 0.15))
      {
        anchor_indices.push_back(0U);
      } else {
        anchor_indices.push_back(tail_start);
        if (reference.points.front().v <= 0.25) {
          anchor_indices.push_back(0U);
        }
      }
      for (const std::size_t anchor_index : anchor_indices) {
        if (best_candidate && best_clearance >= sidestep_accept_clearance_m_) {
          break;
        }
        const ReferencePoint & pivot = reference.points[anchor_index];
        const ReferencePoint & goal_pt = reference.points.back();
        const double yaw_diff = std::abs(std::atan2(
          std::sin(active_goal_yaw - pivot.yaw), std::cos(active_goal_yaw - pivot.yaw)));
        if (yaw_diff <= 0.25 && safety.safe) {
          continue;
        }
        const double half_l = 0.5 * std::max(0.0, footprint_length_) + footprint_safety_margin_;
        const double half_w = 0.5 * std::max(0.0, footprint_width_) + footprint_safety_margin_;
        const double circumradius = std::hypot(half_l, half_w);
        const double min_esdf = circumradius + sidestep_min_esdf_margin_m_;
        const double desired_esdf = circumradius + sidestep_desired_esdf_margin_m_;

        struct SidestepSpot
        {
          double x;
          double y;
          double esdf;
          double detour;
          bool preferred;
        };
        std::vector<SidestepSpot> spots;
        const double radius_scale = sidestep_max_radius_m_ / 0.45;
        const std::array<double, 6> radii{
          0.12 * radius_scale, 0.18 * radius_scale, 0.24 * radius_scale,
          0.30 * radius_scale, 0.38 * radius_scale, sidestep_max_radius_m_};
        std::vector<Eigen::Vector2d> dirs;
        dirs.reserve(17U);
        const Eigen::Vector2d grad = clearance_esdf->getGradient(pivot.x, pivot.y);
        if (grad.allFinite() && grad.norm() > 1e-4) {
          dirs.push_back(grad.normalized());
        }
        for (int k = 0; k < 16; ++k) {
          const double angle = (2.0 * M_PI * static_cast<double>(k)) / 16.0;
          dirs.emplace_back(std::cos(angle), std::sin(angle));
        }
        for (double r : radii) {
          for (const auto & d : dirs) {
            const double tx = pivot.x + r * d.x();
            const double ty = pivot.y + r * d.y();
            const double dist = clearance_esdf->getDistance(tx, ty);
            if (!std::isfinite(dist) || dist < min_esdf) {
              continue;
            }
            bool duplicate = false;
            for (const auto & existing : spots) {
              if (std::hypot(existing.x - tx, existing.y - ty) < 0.04) {
                duplicate = true;
                break;
              }
            }
            if (duplicate) {
              continue;
            }
            const double detour =
              anchor_index == 0U
                ? (2.0 * std::hypot(tx - pivot.x, ty - pivot.y))
                : (std::hypot(tx - pivot.x, ty - pivot.y) +
                   std::hypot(goal_pt.x - tx, goal_pt.y - ty));
            spots.push_back({tx, ty, dist, detour, dist >= desired_esdf});
          }
        }
        std::sort(
          spots.begin(), spots.end(),
          [](const SidestepSpot & a, const SidestepSpot & b) {
            if (a.preferred != b.preferred) {
              return a.preferred;
            }
            if (std::abs(a.detour - b.detour) > 0.04) {
              return a.detour < b.detour;
            }
            return a.esdf > b.esdf;
          });
        const std::size_t max_sidestep_tries = std::min<std::size_t>(
          spots.size(), static_cast<std::size_t>(sidestep_max_tries_));
        for (std::size_t s_idx = 0U; s_idx < max_sidestep_tries; ++s_idx) {
          const auto & spot = spots[s_idx];
          ReferenceTrajectory candidate;
          if (!buildSidestepTerminalYawTurnaround(
              reference, active_goal_yaw, anchor_index, spot.x, spot.y,
              terminal_yaw_relocation_params_, &candidate))
          {
            rejected << "sidestep" << anchor_index << "_" << s_idx << ":build_failed;";
            continue;
          }
          ++built;
          FootprintSafetyResult candidate_safety;
          double candidate_clearance = -std::numeric_limits<double>::infinity();
          if (!evaluateCandidate(
              candidate, "sidestep" + std::to_string(anchor_index) + "_" + std::to_string(s_idx),
              candidate_safety, candidate_clearance))
          {
            continue;
          }
          if (!best_candidate || candidate_clearance > best_clearance + 0.02) {
            best_candidate = std::move(candidate);
            best_safety = std::move(candidate_safety);
            best_clearance = candidate_clearance;
            best_is_sidestep = true;
            best_turn_x = spot.x;
            best_turn_y = spot.y;
          }
          if (best_clearance >= sidestep_accept_clearance_m_) {
            break;
          }
        }
      }
    }

    const bool accept_relocated = best_candidate.has_value() &&
      (!safety.safe || best_clearance > original_min_clearance + sidestep_min_improvement_m_);
    if (accept_relocated) {
      if (best_is_sidestep) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), log_throttle_ms_,
          "【终端航向侧移掉头成功】turn=(%.3f,%.3f) tail_start=%zu "
          "cleared_collisions=%zu clearance=%.3f->%.3f points=%zu。",
          best_turn_x, best_turn_y, tail_start, original_collisions,
          std::isfinite(original_min_clearance) ? original_min_clearance : -1.0,
          best_clearance, best_candidate->points.size());
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), log_throttle_ms_,
          "【终端航向重定位成功】rotation_index=%zu tail_start=%zu "
          "window_start=%zu candidates=%zu built=%zu cleared_collisions=%zu "
          "clearance=%.3f points=%zu rejected=[%s]。",
          best_rotation_index, tail_start, window_start, candidates.size(), built,
          original_collisions, best_clearance, best_candidate->points.size(),
          rejected.str().c_str());
      }
      reference = std::move(*best_candidate);
      safety = std::move(best_safety);
    } else if (!safety.safe) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), log_throttle_ms_,
        "【终端航向重定位失败】tail_start=%zu window_start=%zu candidates=[%s] "
        "built=%zu collisions=%zu rejected=%s；保留现有足迹拒绝路径。",
        tail_start, window_start, candidate_list.str().c_str(), built, original_collisions,
        rejected.str().c_str());
    }
  }
}

void MincoPlannerNode::tryEscapePrefixAndLocalReverse(
  const std::shared_ptr<const PlanningMapSnapshot> & map_snapshot,
  const nav_msgs::msg::OccupancyGrid & planning_grid,
  const std::shared_ptr<const ats_rc_esdf::RcTraversabilityEsdfProvider> & clearance_esdf,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  double start_yaw, double goal_yaw,
  double & active_goal_yaw, bool & active_is_final_goal,
  const std::optional<double> & exploration_lidar_fov,
  const InitialKinematicState * seed_ptr, double used_clearance,
  bool goal_pose_footprint_verified,
  const std::function<bool()> & rolling_budget_exceeded,
  ReferenceTrajectory & reference, FootprintSafetyResult & safety,
  MincoOptimizationTrace & selected_trace, bool & has_spliced_tail,
  EscapePrefixDecision & escape_decision)
{
  // 贴障起步或起步即转角扫墙时，换成"先保持起点 yaw 平移驶离再追回原 yaw"的候选，
  // 优先升级为零冲突或显著降低脱困前缀 yaw 扫掠（避免 MPC 因角点外摆触发 kUnsafeStop）。
  const bool need_hold_yaw = !safety.safe && escape_prefix_params_.enabled &&
    !safety.collisions.empty() &&
    (!escape_decision.allowed || escape_decision.prefix_yaw_sweep_rad > 0.05) &&
    std::min_element(
      safety.collisions.begin(), safety.collisions.end(),
      [](const CollisionSample & a, const CollisionSample & b) {
        return a.trajectory_index < b.trajectory_index;
      })->trajectory_index <= 20U;
  if (need_hold_yaw)
  {
    std::ostringstream tried;
    std::vector<double> hold_lengths {0.20, escape_prefix_params_.max_prefix_length_m};
    if (escape_prefix_params_.monotone_max_contact_depth_m > 0.0 &&
      escape_prefix_params_.monotone_max_prefix_length_m > escape_prefix_params_.max_prefix_length_m)
    {
      hold_lengths.push_back(escape_prefix_params_.monotone_max_prefix_length_m);
    }
    for (const double hold_length : hold_lengths) {
      ReferenceTrajectory candidate;
      if (!holdStartYawForEscape(
          reference, hold_length, terminal_yaw_relocation_params_.yaw_rate_limit, &candidate))
      {
        tried << hold_length << ":build_failed;";
        continue;
      }
      annotateClearance(candidate, *map_snapshot);
      const FootprintSafetyResult candidate_safety =
        safety_checker_.check(candidate, planning_grid);
      EscapePrefixDecision candidate_escape = candidate_safety.safe ?
        EscapePrefixDecision{} :
        evaluateEscapePrefix(candidate.points, candidate_safety.collisions, escape_prefix_params_);
      if (candidate_escape.allowed &&
        !escapePrefixContactAdmitted(
          candidate, candidate_escape, footprint_params_, planning_grid, escape_prefix_params_))
      {
        candidate_escape.prefix_end = 0U;
        candidate_escape.allowed = false;
      }
      const bool improves_escape = candidate_escape.allowed &&
        (!escape_decision.allowed ||
        candidate_escape.prefix_yaw_sweep_rad + 0.05 < escape_decision.prefix_yaw_sweep_rad);
      if (!candidate_safety.safe && !improves_escape) {
        tried << hold_length << ":collisions=" << candidate_safety.collisions.size() <<
          ",prefix_end=" << candidate_escape.candidate_prefix_end <<
          ",yaw_sweep=" << candidate_escape.prefix_yaw_sweep_rad << ';';
        continue;
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), log_throttle_ms_,
        "【脱困航向保持】接受：长度=%.2f m safe=%d 冲突=%zu 前缀末端=%zu yaw_sweep=%.3f。",
        hold_length, candidate_safety.safe ? 1 : 0, candidate_safety.collisions.size(),
        candidate_escape.prefix_end, candidate_escape.prefix_yaw_sweep_rad);
      reference = std::move(candidate);
      safety = candidate_safety;
      escape_decision = candidate_escape;
      break;
    }
    if (!safety.safe && !escape_decision.allowed) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), log_throttle_ms_, "【脱困航向保持失败】已尝试：%s", tried.str().c_str());
    }
  }
  // 局部倒退脱困 / 窄区起步原地转向重定位：
  // 1) 当近端存在足迹冲突且零位点尚未被完全锁死时，尝试保持当前航向直线倒退/沿梯度或出发切向平移至更高净空锚点；
  // 2) 当路径本身安全但起点原地大角度转向矩形净空极窄（< 0.035 m，如隧道口斜角起步扫过 ±45° 峰值外接圆导致跟踪微抖擦边），
  //    先沿出发切向/梯度保持起点航向直驶 0.25~0.65 m 脱出窄口至开阔锚点再完成原地旋转，严格要求组合轨迹零冲突且旋转净空显著提升。
  bool tight_start_inplace_turn = false;
  double start_turn_min_clearance = std::numeric_limits<double>::infinity();
  double start_turn_end_yaw = start_yaw;
  double start_pose_clearance = std::numeric_limits<double>::infinity();
  if (safety.safe && !reference.points.empty() && clearance_esdf && clearance_esdf->available() &&
    std::hypot(
      goal.pose.position.x - start.pose.position.x,
      goal.pose.position.y - start.pose.position.y) >= 0.35 &&
    (!seed_ptr || !seed_ptr->valid || seed_ptr->velocity.norm() <= 0.20))
  {
    if (!std::isfinite(reference.points.front().clearance)) {
      annotateClearance(reference, *map_snapshot);
    }
    start_pose_clearance = reference.points.front().clearance;
    double max_start_dyaw = 0.0;
    const std::size_t scan_limit = std::min<std::size_t>(reference.points.size(), 40U);
    for (std::size_t i = 0U; i < scan_limit; ++i) {
      const auto & pt = reference.points[i];
      if (std::hypot(pt.x - start.pose.position.x, pt.y - start.pose.position.y) > 0.08) {
        break;
      }
      const double dy = std::abs(std::remainder(pt.yaw - start_yaw, 2.0 * M_PI));
      max_start_dyaw = std::max(max_start_dyaw, dy);
      if (std::isfinite(pt.clearance)) {
        start_turn_min_clearance = std::min(start_turn_min_clearance, pt.clearance);
      }
      start_turn_end_yaw = pt.yaw;
    }
    tight_start_inplace_turn =
      (max_start_dyaw >= 0.25) &&
      std::isfinite(start_turn_min_clearance) &&
      (start_turn_min_clearance < 0.035);
  }
  if (((!safety.safe && !safety.collisions.empty()) || tight_start_inplace_turn) &&
    !rolling_budget_exceeded() &&
    (!seed_ptr || !seed_ptr->valid || seed_ptr->velocity.norm() <= 0.20))
  {
    const std::size_t earliest_conflict = (!safety.collisions.empty()) ?
      std::min_element(
        safety.collisions.begin(), safety.collisions.end(),
        [](const CollisionSample & a, const CollisionSample & b) {
          return a.trajectory_index < b.trajectory_index;
        })->trajectory_index : 0U;
    const bool near_start_conflict =
      !safety.collisions.empty() &&
      (earliest_conflict <= 24U ||
       (earliest_conflict < reference.points.size() &&
        std::hypot(
          reference.points[earliest_conflict].x - start.pose.position.x,
          reference.points[earliest_conflict].y - start.pose.position.y) <= 0.35));
    if ((tight_start_inplace_turn || near_start_conflict) &&
      clearance_esdf && clearance_esdf->available())
    {
      const double sx = start.pose.position.x;
      const double sy = start.pose.position.y;
      const double start_d = clearance_esdf->getDistance(sx, sy);
      std::vector<Eigen::Vector2d> dirs{
        Eigen::Vector2d(-std::cos(start_yaw), -std::sin(start_yaw)),
        Eigen::Vector2d(std::cos(start_yaw), std::sin(start_yaw)),
        Eigen::Vector2d(-std::sin(start_yaw), std::cos(start_yaw)),
        Eigen::Vector2d(std::sin(start_yaw), -std::cos(start_yaw))};
      const Eigen::Vector2d grad = clearance_esdf->getGradient(sx, sy);
      if (grad.norm() > 0.20) {
        dirs.insert(dirs.begin(), grad.normalized());
      }
      for (const auto & pt : reference.points) {
        const double dep_d = std::hypot(pt.x - sx, pt.y - sy);
        if (dep_d >= 0.25) {
          const Eigen::Vector2d dep_dir((pt.x - sx) / dep_d, (pt.y - sy) / dep_d);
          dirs.insert(dirs.begin(), dep_dir);
          dirs.push_back(-dep_dir);
          break;
        }
      }
      const double circum_radius = std::hypot(
        0.5 * footprint_params_.length + footprint_params_.safety_margin,
        0.5 * footprint_params_.width + footprint_params_.safety_margin);
      const std::array<double, 3> backoff_dists{0.25, 0.45, 0.65};
      bool escaped = false;
      for (const auto & dir : dirs) {
        if (escaped || rolling_budget_exceeded()) {
          break;
        }
        for (const double dist : backoff_dists) {
          if (rolling_budget_exceeded()) {
            break;
          }
          const double ax = sx + dir.x() * dist;
          const double ay = sy + dir.y() * dist;
          const double ad = clearance_esdf->getDistance(ax, ay);
          const bool anchor_clear_enough =
            std::isfinite(ad) &&
            (ad > std::max(0.32, start_d + 0.02) ||
             (!tight_start_inplace_turn && ad >= circum_radius + 0.015 && ad >= start_d - 0.01));
          if (!anchor_clear_enough) {
            continue;
          }
          ReferenceTrajectory backoff;
          backoff.header = reference.header;
          const double v_cap = std::max(0.25, terminal_yaw_relocation_params_.sidestep_max_speed);
          const double a_cap = std::max(0.40, terminal_yaw_relocation_params_.sidestep_max_accel);
          const double dur = std::max({
            0.35, 1.875 * dist / v_cap, std::sqrt(5.7735026919 * dist / a_cap)});
          const double sample_dt = std::max(0.02, terminal_yaw_relocation_params_.sample_period);
          const int steps = std::max(4, static_cast<int>(std::ceil(dur / sample_dt)));
          backoff.points.reserve(static_cast<std::size_t>(steps + 1));
          for (int k = 0; k <= steps; ++k) {
            const double u = static_cast<double>(k) / static_cast<double>(steps);
            const double u2 = u * u;
            const double u3 = u2 * u;
            const double b = u3 * (10.0 - 15.0 * u + 6.0 * u2);
            const double db = (30.0 * u2 - 60.0 * u3 + 30.0 * u2 * u2) / dur;
            const double ddb = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (dur * dur);
            ReferencePoint pt;
            pt.t = dur * u;
            pt.s = dist * b;
            pt.x = sx + dir.x() * dist * b;
            pt.y = sy + dir.y() * dist * b;
            pt.vx = dir.x() * dist * db;
            pt.vy = dir.y() * dist * db;
            pt.v = std::hypot(pt.vx, pt.vy);
            pt.ax = dir.x() * dist * ddb;
            pt.ay = dir.y() * dist * ddb;
            pt.yaw = start_yaw;
            pt.yaw_rate = 0.0;
            backoff.points.push_back(pt);
          }
          const FootprintSafetyResult backoff_safety =
            safety_checker_.check(backoff, planning_grid, clearance_esdf.get());
          bool backoff_escape_ok = false;
          if (!tight_start_inplace_turn && !backoff_safety.safe && escape_prefix_params_.enabled) {
            EscapePrefixDecision be = evaluateEscapePrefix(
              backoff.points, backoff_safety.collisions, escape_prefix_params_);
            backoff_escape_ok = be.allowed &&
              escapePrefixContactAdmitted(
                backoff, be, footprint_params_, planning_grid, escape_prefix_params_);
          }
          if (!backoff_safety.safe && !backoff_escape_ok) {
            continue;
          }
          geometry_msgs::msg::PoseStamped anchor_pose = start;
          anchor_pose.pose.position.x = ax;
          anchor_pose.pose.position.y = ay;
          double local_clearance = used_clearance;
          const GridSearchResult tail_search = runGraphSearch(
            planning_grid, anchor_pose, goal, goal_pose_footprint_verified,
            local_clearance, map_snapshot->blocked_squared_cells.get());
          if (!tail_search.success || tail_search.path.poses.size() < 2U) {
            continue;
          }
          nav_msgs::msg::Path tail_guide_path = tail_search.path;
          double tail_goal_yaw = goal_yaw;
          bool tail_is_final = active_is_final_goal && !tail_search.partial;
          bool tail_spliced = false;
          if (rolling_horizon_enabled_ &&
            pathArcLength(tail_guide_path) >
              rolling_horizon_length_m_ + rolling_min_tail_length_m_)
          {
            SplitGuideResult tail_split = splitPathAtArcLength(
              tail_guide_path, rolling_horizon_length_m_, rolling_min_tail_length_m_);
            if (tail_split.valid) {
              tail_guide_path = std::move(tail_split.prefix);
              tail_goal_yaw = std::atan2(
                tail_split.junction_tangent.y(), tail_split.junction_tangent.x());
              tail_is_final = false;
              tail_spliced = true;
            }
          }
          MincoOptimizationTrace tail_trace;
          ReferenceTrajectory tail_traj = optimizer_.optimize(
            tail_guide_path, clearance_esdf.get(), nullptr, nullptr,
            &planning_grid, &safety_checker_, &tail_trace, nullptr,
            map_snapshot->blocked_squared_cells.get());
          if (!tail_traj.valid()) {
            continue;
          }
          // 在开阔锚点（ad >= circum_radius + 0.01）允许原地先旋转至入洞/目标航向，再接剩余路径，
          // 解决洞口近旁斜角起步无法在原位旋转或原地旋转净空极窄的零冲突规划问题（如 T3 goal_34/goal_41）。
          std::vector<double> anchor_yaws;
          if (tight_start_inplace_turn && ad >= circum_radius + 0.01 &&
            std::abs(std::remainder(start_turn_end_yaw - start_yaw, 2.0 * M_PI)) > 0.15)
          {
            anchor_yaws.push_back(start_turn_end_yaw);
          }
          anchor_yaws.push_back(start_yaw);
          if (ad >= circum_radius + 0.01) {
            if (std::abs(std::remainder(tail_goal_yaw - start_yaw, 2.0 * M_PI)) > 0.15) {
              anchor_yaws.push_back(tail_goal_yaw);
            }
            const double opp_goal_yaw = std::remainder(tail_goal_yaw + M_PI, 2.0 * M_PI);
            if (std::abs(std::remainder(opp_goal_yaw - start_yaw, 2.0 * M_PI)) > 0.15) {
              anchor_yaws.push_back(opp_goal_yaw);
            }
          }
          for (const double anchor_yaw : anchor_yaws) {
            ReferenceTrajectory backoff_with_turn = backoff;
            const double dyaw = std::remainder(anchor_yaw - start_yaw, 2.0 * M_PI);
            if (std::abs(dyaw) > 1e-3) {
              const double w_lim = std::max(0.5, terminal_yaw_relocation_params_.yaw_rate_limit);
              const double a_lim = std::max(0.5, 0.85 * yaw_planner_.params().yaw_acceleration_limit);
              const double dist_y = std::abs(dyaw);
              const double t_acc = std::min(w_lim / a_lim, std::sqrt(dist_y / a_lim));
              const double v_pk = a_lim * t_acc;
              const double d_acc = 0.5 * a_lim * t_acc * t_acc;
              const double t_cr = std::max(0.0, (dist_y - 2.0 * d_acc) / std::max(1e-6, v_pk));
              const double turn_dur = std::max(0.05, 2.0 * t_acc + t_cr);
              const int turn_steps = std::max(2, static_cast<int>(std::ceil(turn_dur / 0.05)));
              const ReferencePoint base_pt = backoff_with_turn.points.back();
              const double sgn = dyaw >= 0.0 ? 1.0 : -1.0;
              for (int tk = 1; tk <= turn_steps; ++tk) {
                const double tau = turn_dur * static_cast<double>(tk) / static_cast<double>(turn_steps);
                double th = 0.0, om = 0.0;
                if (tau <= t_acc) { th = 0.5 * a_lim * tau * tau; om = a_lim * tau; }
                else if (tau <= t_acc + t_cr) { th = d_acc + v_pk * (tau - t_acc); om = v_pk; }
                else { const double rem = std::max(0.0, turn_dur - tau); th = dist_y - 0.5 * a_lim * rem * rem; om = a_lim * rem; }
                ReferencePoint rp = base_pt;
                rp.t = base_pt.t + tau;
                rp.vx = rp.vy = rp.v = rp.ax = rp.ay = 0.0;
                rp.yaw = std::remainder(start_yaw + sgn * th, 2.0 * M_PI);
                rp.yaw_rate = (tk == turn_steps) ? 0.0 : (sgn * om);
                backoff_with_turn.points.push_back(rp);
              }
            }
            ReferenceTrajectory tail_cand = tail_traj;
            tail_cand.header.stamp = now();
            planYaw(
              tail_cand, *map_snapshot, anchor_yaw, tail_goal_yaw, tail_is_final,
              exploration_lidar_fov);
            ReferenceTrajectory combined = spliceReferenceTrajectories(
              backoff_with_turn, tail_cand, backoff_with_turn.totalTime());
            if (!combined.valid()) {
              continue;
            }
            annotateClearance(combined, *map_snapshot);
            const FootprintSafetyResult combined_safety =
              safety_checker_.check(combined, planning_grid, clearance_esdf.get());
            if (tight_start_inplace_turn) {
              if (!combined_safety.safe) {
                continue;
              }
              const double backoff_floor =
                (std::isfinite(start_pose_clearance) ? std::min(start_pose_clearance, 0.035) :
                start_turn_min_clearance) - 0.003;
              bool backoff_clr_ok = true;
              const std::size_t backoff_end = std::min(backoff.points.size(), combined.points.size());
              for (std::size_t k = 0U; k < backoff_end; ++k) {
                if (!std::isfinite(combined.points[k].clearance) ||
                  combined.points[k].clearance < backoff_floor)
                {
                  backoff_clr_ok = false;
                  break;
                }
              }
              if (!backoff_clr_ok) {
                continue;
              }
              double combined_rot_min_clr = std::numeric_limits<double>::infinity();
              const std::size_t rot_scan_end = std::min<std::size_t>(
                combined.points.size(), backoff_with_turn.points.size() + 30U);
              for (std::size_t k = 1U; k < rot_scan_end; ++k) {
                const double step_dy = std::abs(std::remainder(
                  combined.points[k].yaw - combined.points[k - 1U].yaw, 2.0 * M_PI));
                if (std::abs(combined.points[k].yaw_rate) > 0.05 || step_dy > 0.01) {
                  if (std::isfinite(combined.points[k].clearance)) {
                    combined_rot_min_clr = std::min(combined_rot_min_clr, combined.points[k].clearance);
                  }
                }
              }
              if (!std::isfinite(combined_rot_min_clr) ||
                combined_rot_min_clr < start_turn_min_clearance + 0.025)
              {
                continue;
              }
              RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), log_throttle_ms_,
                "【起步转向重定位成功】anchor=(%.3f,%.3f) dist=%.2f m rot_clearance=%.3f->%.3f anchor_yaw=%.2f points=%zu。",
                ax, ay, dist, start_turn_min_clearance, combined_rot_min_clr, anchor_yaw,
                combined.points.size());
              reference = std::move(combined);
              safety = combined_safety;
              escape_decision = EscapePrefixDecision{};
              if (tail_spliced) {
                has_spliced_tail = true;
                active_goal_yaw = tail_goal_yaw;
                active_is_final_goal = false;
              }
              selected_trace = std::move(tail_trace);
              escaped = true;
              break;
            }
            EscapePrefixDecision combined_escape;
            bool combined_improves_escape = false;
            if (!combined_safety.safe && backoff_escape_ok) {
              combined_escape = evaluateEscapePrefix(
                combined.points, combined_safety.collisions, escape_prefix_params_);
              if (combined_escape.allowed && escapePrefixContactAdmitted(
                  combined, combined_escape, footprint_params_, planning_grid,
                  escape_prefix_params_))
              {
                combined_improves_escape = !escape_decision.allowed ||
                  combined_escape.prefix_yaw_sweep_rad + 0.05 <
                    escape_decision.prefix_yaw_sweep_rad;
              }
            }
            if (!combined_safety.safe && !combined_improves_escape) {
              continue;
            }
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), log_throttle_ms_,
              "【局部倒退脱困成功】anchor=(%.3f,%.3f) dist=%.2f m clearance=%.3f->%.3f anchor_yaw=%.2f safe=%d yaw_sweep=%.3f points=%zu。",
              ax, ay, dist, start_d, ad, anchor_yaw, combined_safety.safe ? 1 : 0,
              combined_escape.prefix_yaw_sweep_rad, combined.points.size());
            reference = std::move(combined);
            safety = combined_safety;
            escape_decision = combined_escape;
            if (tail_spliced) {
              has_spliced_tail = true;
              active_goal_yaw = tail_goal_yaw;
              active_is_final_goal = false;
            }
            selected_trace = std::move(tail_trace);
            escaped = true;
            break;
          }
          if (escaped) {
            break;
          }
        }
      }
    }
  }
}

void MincoPlannerNode::finalizeAndCommitReference(
  PlanGoalCommitContext & ctx, const EscapePrefixDecision & escape_decision)
{
  const std::uint64_t goal_id = ctx.goal_id;
  const std::uint64_t localization_epoch = ctx.localization_epoch;
  const std::uint64_t plan_request_sequence = ctx.plan_request_sequence;
  const std::uint64_t map_publication_sequence = ctx.map_publication_sequence;
  const bool report_status = ctx.report_status;
  const bool keep_active_reference = ctx.keep_active_reference;
  const auto & plan_wall_begin = ctx.plan_wall_begin;
  const auto & plan_begin_time = ctx.plan_begin_time;
  const auto & committed_for_start = ctx.committed_for_start;
  const auto & map_snapshot = ctx.map_snapshot;
  const std::uint64_t map_health_epoch = ctx.map_health_epoch;
  const auto & planning_grid = ctx.planning_grid;
  const auto & clearance_esdf = ctx.clearance_esdf;
  const auto & start = ctx.start;
  const double active_goal_yaw = ctx.active_goal_yaw;
  const bool active_is_final_goal = ctx.active_is_final_goal;
  const auto & replan_start = ctx.replan_start;
  const bool replan_frame_matches = ctx.replan_frame_matches;
  const double replan_elapsed_sec = ctx.replan_elapsed_sec;
  const double measured_start_x = ctx.measured_start_x;
  const double measured_start_y = ctx.measured_start_y;
  const auto & search_result = ctx.search_result;
  const double search_wall_ms = ctx.search_wall_ms;
  const double minco_wall_ms = ctx.minco_wall_ms;
  const auto & exploration_lidar_fov = ctx.exploration_lidar_fov;
  auto & reference = ctx.reference;
  auto & safety = ctx.safety;
  const auto & selected_trace = ctx.selected_trace;
  const bool has_spliced_tail = ctx.has_spliced_tail;
  const bool esdf_fallback_used = ctx.esdf_fallback_used;
  const bool local_repair_used = ctx.local_repair_used;
  const auto & elapsedWallMs = ctx.elapsed_wall_ms;
  const auto & fail = ctx.fail;

  TrajectoryQualityMetrics quality = quality_evaluator_.evaluate(
    reference, clearance_esdf.get(), footprintSamples(planning_grid),
    selected_trace.segment_durations);
  for (const CollisionSample & collision : safety.collisions) {
    if (collision.swept) {
      ++quality.swept_collision_count;
    } else {
      ++quality.footprint_collision_count;
    }
  }
  if (!quality.finite || !quality.strictly_monotonic_time) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms_, "【MINCO拒绝】导数包含非有限值或时间不单调。");
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_OPTIMIZER,
      map_snapshot->generation);
    return;
  }
  // Nominal commits only: escape-from-contact may need a short lateral shove.
  // d21 gen173 committed length_ratio=5.496 lateral=7.424 and drove north of spawn.
  if (safety.safe && !admitsCommitGeometry(quality, commit_geometry_limits_)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms_,
      "【MINCO拒绝】绕行轨迹提交前未通过几何约束（length_ratio=%.3f max=%.3f "
      "lateral=%.3f m max=%.3f m path_length=%.2f direct=%.2f）。",
      quality.length_ratio, commit_geometry_limits_.max_length_ratio,
      quality.max_lateral_deviation, commit_geometry_limits_.max_lateral_deviation_m,
      quality.path_length, quality.direct_length);
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_NO_PATH,
      map_snapshot->generation);
    return;
  }
  // 小陀螺：开启时对整条参考生成自旋 yaw（开阔段自旋，窄段前 spin_align_lookahead 起回到规划 yaw，
  // 窄段后 spin_resume_after 再自旋），重做轮速时间缩放和足迹门禁；门禁不过就沿用规划 yaw，
  // 授权按原规则判定。
  std::uint8_t yaw_authority = selectYawAuthority(
    reference, force_body_yaw_follow_, body_yaw_follow_clearance_);
  std::vector<TunnelSegment> forward_tunnels;
  if (tunnel_yaw_params_.enabled && clearance_esdf) {
    auto center = reference;
    annotatePositionClearance(center, *map_snapshot);
    forward_tunnels = detectTunnelSegments(center, *clearance_esdf, tunnel_yaw_params_);
    resolveTerminalTunnelGoalAlignment(
      forward_tunnels, center, active_goal_yaw, active_is_final_goal, tunnel_yaw_params_);
  }
  if (!forwardTunnelEntriesAligned(reference, forward_tunnels, tunnel_yaw_params_)) {
    std::size_t bad_index = 0U;
    double bad_yaw = 0.0;
    double bad_target = 0.0;
    double bad_width = 0.0;
    for (const auto & tunnel : forward_tunnels) {
      if (!tunnel.forward_alignment || tunnel.axis_yaw.empty()) {
        continue;
      }
      const double entry_s = reference.points[tunnel.begin].s - tunnel_yaw_params_.front_extent;
      std::size_t first = tunnel.begin;
      while (first > 1U && reference.points[first - 1U].s >= entry_s) {
        --first;
      }
      for (std::size_t idx = first; idx <= tunnel.end; ++idx) {
        const auto local_index = idx > tunnel.begin ? idx - tunnel.begin : 0U;
        const double target = tunnel.axis_yaw[local_index] + tunnel_yaw_params_.yaw_offset;
        if (std::abs(std::atan2(
            std::sin(reference.points[idx].yaw - target),
            std::cos(reference.points[idx].yaw - target))) > 0.20)
        {
          bad_index = idx;
          bad_yaw = reference.points[idx].yaw;
          bad_target = target;
          bad_width = tunnel.width_estimate;
          break;
        }
      }
      if (bad_width > 0.0) {
        break;
      }
    }
    RCLCPP_WARN(
      get_logger(),
      "【洞口对齐拒绝】目标=%llu 快照=%llu，候选进入窄通道前未对向入口 "
      "(idx=%zu/%zu yaw=%.3f target=%.3f width=%.3f)。",
      static_cast<unsigned long long>(goal_id),
      static_cast<unsigned long long>(map_snapshot->publication_sequence),
      bad_index, reference.points.size(), bad_yaw, bad_target, bad_width);
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_FOOTPRINT,
      map_snapshot->generation);
    return;
  }
  if (keep_active_reference && committed_for_start && reference.points.size() >= 2U)
  {
    const double seed_speed = std::hypot(replan_start.vx, replan_start.vy);
    const double head_dv = std::hypot(
      reference.points.front().vx - replan_start.vx,
      reference.points.front().vy - replan_start.vy);
    if (seed_speed > 0.50 && head_dv > 0.35) {
      const auto & p0 = reference.points.front();
      std::size_t probe = reference.points.size() - 1U;
      for (std::size_t idx = 1U; idx < reference.points.size(); ++idx) {
        if (std::hypot(reference.points[idx].x - p0.x, reference.points[idx].y - p0.y) >= 0.30) {
          probe = idx;
          break;
        }
      }
      const double dx = reference.points[probe].x - p0.x;
      const double dy = reference.points[probe].y - p0.y;
      const double dnorm = std::hypot(dx, dy);
      const double cos_align = dnorm > 1e-6 ?
        (replan_start.vx * dx + replan_start.vy * dy) / (seed_speed * dnorm) : 1.0;
      if (cos_align < -0.25) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), log_throttle_ms_,
          "【无停车重规划拒绝】高速反向起点速度跳变=%.3f m/s (cos=%.2f, seed_scale=%.2f, "
          "seed_v=(%.2f,%.2f), ref_v=(%.2f,%.2f))，保留当前安全参考避免高速甩尾。",
          head_dv, cos_align, selected_trace.seed_scale, replan_start.vx, replan_start.vy,
          reference.points.front().vx, reference.points.front().vy);
        fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_OPTIMIZER,
          map_snapshot->generation);
        return;
      }
    }
  }
  bool robot_in_or_arming_tunnel = false;
  if (tunnel_lock_gimbal_ && !forward_tunnels.empty() && !reference.points.empty()) {
    for (const auto & tunnel : forward_tunnels) {
      const double dyn_pre = computeDynamicPreAlignDistance(
        reference, tunnel, reference.points.front().yaw,
        replan_start.yaw_rate, tunnel_yaw_params_,
        spin_yaw_params_.blend_rate_limit, spin_yaw_params_.angular_accel);
      const TunnelTraversalPhase start_phase = classifyTunnelTraversalPhase(
        reference, 0U, tunnel, dyn_pre, tunnel_yaw_params_);
      if (start_phase == TunnelTraversalPhase::kArmed ||
        start_phase == TunnelTraversalPhase::kCommitted ||
        start_phase == TunnelTraversalPhase::kExit)
      {
        robot_in_or_arming_tunnel = true;
        break;
      }
    }
  }
  const bool escape_commit = !safety.safe && !publish_unsafe_trajectory_ &&
    !keep_active_reference && !search_result.scan_turn &&
    escape_prefix_params_.enabled && escape_decision.allowed;
  if (robot_in_or_arming_tunnel || search_result.scan_turn ||
    exploration_lidar_fov.has_value() || escape_commit)
  {
    // 隧道内、盲区扫描与接触脱困段严格采用 BODY_YAW_FOLLOW（脱困期间禁止小陀螺自旋）。
    yaw_authority = ats_navigation_interfaces::msg::PlannerStatus::YAW_AUTHORITY_BODY_YAW_FOLLOW;
  }
  if (spin_policy_.enabled && !force_body_yaw_follow_ && !search_result.scan_turn && !escape_commit) {
    ReferenceTrajectory spun = reference;
    if (const auto * bsq = map_snapshot->blocked_squared_cells.get();
      bsq && bsq->size() == planning_grid.data.size() && planning_grid.info.resolution > 0.0)
    {
      // Use yaw-invariant center-to-blocked distance minus inscribed half-width so spin_min_clearance
      // does not double-count the 45-deg rectangular corner diagonal against annotateClearance.
      const double hw = 0.5 * std::min(footprint_length_, footprint_width_) + footprint_safety_margin_;
      for (auto & pt : spun.points) {
        int ix = 0, iy = 0; std::int8_t cell = -1;
        if (sampleOccupancyGridCell(planning_grid, pt.x, pt.y, cell, &ix, &iy)) {
          pt.clearance = std::sqrt((*bsq)[static_cast<std::size_t>(iy) * planning_grid.info.width + ix]) * planning_grid.info.resolution - hw;
        }
      }
    }
    SpinYawParams spin_params = spin_yaw_params_;
    spin_params.initial_rate = replan_start.yaw_rate;
    spin_params.stop_before_narrow_m = spin_policy_.align_lookahead_m;
    spin_params.wheel_speed_limit = wheel_speed_time_scaling_params_.wheel_speed_limit;
    spin_params.wheel_radius_eff = std::hypot(
      wheel_speed_time_scaling_params_.wheel_offset_x, wheel_speed_time_scaling_params_.wheel_offset_y);
    spin_params.align_terminal_yaw = ctx.active_is_final_goal || exploration_lidar_fov.has_value();
    spin_params.keep_at_open_goal = spin_yaw_params_.keep_at_open_goal &&
      ctx.active_is_final_goal && !search_result.partial && !exploration_lidar_fov.has_value();
    bool spin_ok = applySpinYaw(
      spun, spin_params, forward_tunnels.empty() ? nullptr : &forward_tunnels, &tunnel_yaw_params_);
    const bool attempted = spin_ok;
    FootprintSafetyResult spun_safety;
    if (spin_ok) {
      applyWheelSpeedTimeScaling(spun, wheel_speed_time_scaling_params_);
      annotateClearance(spun, *map_snapshot);
      spun_safety = safety_checker_.check(spun, planning_grid, clearance_esdf.get());
      spin_ok = spun.valid() && spun_safety.safe &&
        forwardTunnelEntriesAligned(spun, forward_tunnels, tunnel_yaw_params_);
    }
    if (spin_ok) {
      reference = std::move(spun);
      safety = std::move(spun_safety);
      quality = quality_evaluator_.evaluate(
        reference, clearance_esdf.get(), footprintSamples(planning_grid), selected_trace.segment_durations);
      if (!robot_in_or_arming_tunnel) {
        yaw_authority = ats_navigation_interfaces::msg::PlannerStatus::YAW_AUTHORITY_SPIN;
      }
    } else if (attempted) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms_, "【小陀螺回退】自旋 yaw 未通过足迹门禁或序列无效，沿用规划 yaw。");
    }
  }
  if (!safety.safe && !escape_commit) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), log_throttle_ms_,
      "【最终提交拒绝】参考仍有 %zu 个足迹冲突；不满足脱困条件，保持急停。", safety.collisions.size());
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_FOOTPRINT, map_snapshot->generation);
    return;
  }
  if (escape_commit) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms_,
      "【脱困提交】放行有界单调脱困参考：冲突=%zu prefix_end=%zu length=%.3f m yaw_sweep=%.3f rad。",
      escape_decision.collision_count, escape_decision.prefix_end,
      escape_decision.prefix_length_m, escape_decision.prefix_yaw_sweep_rad);
  }
  nav_msgs::msg::Path control_reference;
  geometry_msgs::msg::TransformStamped control_from_grid;
  control_from_grid.header.frame_id.clear();
  if (!transformPathToGlobal(toPath(reference), control_reference, &control_from_grid)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), log_throttle_ms_, "【参考发布失败】控制坐标系转换失败，未发布 MINCO 参考。");
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_REFERENCE_TF, map_snapshot->generation);
    return;
  }
  const double total_plan_wall_ms = elapsedWallMs();
  if (plan_hard_wall_budget_ms_ > 0.0 && total_plan_wall_ms > plan_hard_wall_budget_ms_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms_,
      "【规划墙钟超预算】goal=%llu total_wall_ms=%.2f > hard_budget=%.2f，按契约拒绝提交。",
      static_cast<unsigned long long>(goal_id), total_plan_wall_ms, plan_hard_wall_budget_ms_);
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_OPTIMIZER,
      map_snapshot->generation);
    return;
  }
  PlannerCommitTelemetry telemetry;
  telemetry.grid_topic = planning_snapshot_topic_.empty() ? grid_topic_ : planning_snapshot_topic_;
  telemetry.validation_frame = planning_grid.header.frame_id.empty() ?
    global_frame_ : planning_grid.header.frame_id;
  telemetry.gate_collision_count =
    static_cast<std::uint32_t>(safety.collisions.size());
  telemetry.gate_collision_indices = formatCollisionIndices(safety.collisions);
  telemetry.occupancy_digest = planning_digest::occupancyDigest(planning_grid);
  telemetry.content_digest = planning_digest::pathContentDigest(control_reference);
  telemetry.reference_point_count =
    static_cast<std::uint32_t>(reference.points.size());
  telemetry.is_partial_subgoal = search_result.partial || !active_is_final_goal;
  telemetry.has_spliced_tail = has_spliced_tail;
  telemetry.search_wall_ms = static_cast<float>(search_wall_ms);
  telemetry.minco_wall_ms = static_cast<float>(minco_wall_ms);
  telemetry.total_plan_wall_ms = static_cast<float>(total_plan_wall_ms);
  if (control_reference.poses.size() == reference.points.size()) {
    double rot_cos = 1.0;
    double rot_sin = 0.0;
    if (!control_from_grid.header.frame_id.empty()) {
      tf2::Transform tf_ctrl_from_grid;
      tf2::fromMsg(control_from_grid.transform, tf_ctrl_from_grid);
      const auto & basis = tf_ctrl_from_grid.getBasis();
      const double delta_yaw = std::atan2(basis[1][0], basis[0][0]);
      rot_cos = std::cos(delta_yaw);
      rot_sin = std::sin(delta_yaw);
    }
    const std::size_t n_pts = reference.points.size();
    telemetry.reference_vx.reserve(n_pts);
    telemetry.reference_vy.reserve(n_pts);
    telemetry.reference_ax.reserve(n_pts);
    telemetry.reference_ay.reserve(n_pts);
    telemetry.reference_yaw_rate.reserve(n_pts);
    for (const auto & pt : reference.points) {
      telemetry.reference_vx.push_back(rot_cos * pt.vx - rot_sin * pt.vy);
      telemetry.reference_vy.push_back(rot_sin * pt.vx + rot_cos * pt.vy);
      telemetry.reference_ax.push_back(rot_cos * pt.ax - rot_sin * pt.ay);
      telemetry.reference_ay.push_back(rot_sin * pt.ax + rot_cos * pt.ay);
      telemetry.reference_yaw_rate.push_back(pt.yaw_rate);
    }
  }
  {
    std::lock_guard<std::mutex> stats_lock(plan_wall_stats_.mutex);
    constexpr std::size_t kMaxSamples = 2048U;
    ++plan_wall_stats_.calls;
    if (minco_wall_ms > minco_stage_budget_ms_) {
      ++plan_wall_stats_.minco_over_budget;
    }
    if (total_plan_wall_ms > plan_wall_budget_ms_) {
      ++plan_wall_stats_.plan_over_budget;
    }
    if (plan_wall_stats_.minco_samples_ms.size() < kMaxSamples) {
      plan_wall_stats_.minco_samples_ms.push_back(minco_wall_ms);
      plan_wall_stats_.total_samples_ms.push_back(total_plan_wall_ms);
    } else {
      const std::size_t idx = plan_wall_stats_.ring_cursor % kMaxSamples;
      plan_wall_stats_.minco_samples_ms[idx] = minco_wall_ms;
      plan_wall_stats_.total_samples_ms[idx] = total_plan_wall_ms;
      ++plan_wall_stats_.ring_cursor;
    }
    const double minco_p50 = empiricalPercentile(plan_wall_stats_.minco_samples_ms, 0.50);
    const double minco_p95 = empiricalPercentile(plan_wall_stats_.minco_samples_ms, 0.95);
    const double minco_max = empiricalPercentile(plan_wall_stats_.minco_samples_ms, 1.00);
    const double plan_p50 = empiricalPercentile(plan_wall_stats_.total_samples_ms, 0.50);
    const double plan_p95 = empiricalPercentile(plan_wall_stats_.total_samples_ms, 0.95);
    const double plan_p99 = empiricalPercentile(plan_wall_stats_.total_samples_ms, 0.99);
    const double plan_max = empiricalPercentile(plan_wall_stats_.total_samples_ms, 1.00);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "TRACE plan_wall_stats calls=%llu search_ms=%.2f minco_ms=%.2f total_ms=%.2f "
      "minco_p50_ms=%.2f minco_p95_ms=%.2f minco_max_ms=%.2f "
      "plan_p50_ms=%.2f plan_p95_ms=%.2f plan_p99_ms=%.2f plan_max_ms=%.2f "
      "minco_over_budget=%llu plan_over_budget=%llu spliced=%d partial=%d",
      static_cast<unsigned long long>(plan_wall_stats_.calls),
      search_wall_ms, minco_wall_ms, total_plan_wall_ms,
      minco_p50, minco_p95, minco_max,
      plan_p50, plan_p95, plan_p99, plan_max,
      static_cast<unsigned long long>(plan_wall_stats_.minco_over_budget),
      static_cast<unsigned long long>(plan_wall_stats_.plan_over_budget),
      has_spliced_tail ? 1 : 0, search_result.partial ? 1 : 0);
  }
  const double commit_elapsed_sec = std::max(0.0, (now() - plan_begin_time).seconds());
  if (keep_active_reference && replan_start.source == ReplanStartSource::kCommitted &&
    commit_elapsed_sec > replan_start.start_delay_sec + 0.04 &&
    std::hypot(replan_start.vx, replan_start.vy) > 0.35)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), log_throttle_ms_,
      "【无停车重规划拒绝】起点前瞻已过期(elapsed=%.3fs > lead=%.3fs)，保留当前安全参考。",
      commit_elapsed_sec, replan_start.start_delay_sec);
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_OPTIMIZER, map_snapshot->generation);
    return;
  }
  const double remaining_origin_delay =
    std::max(0.0, replan_start.start_delay_sec - commit_elapsed_sec);
  if (!publishReferenceIfCurrent(map_snapshot, map_health_epoch,
                                 control_reference, reference, goal_id, localization_epoch,
                                 plan_request_sequence, map_publication_sequence, yaw_authority,
                                 report_status, telemetry,
                                 control_from_grid.header.frame_id.empty() ?
                                 nullptr : &control_from_grid,
                                 remaining_origin_delay,
                                 keep_active_reference,
                                 search_result.scan_turn)) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), log_throttle_ms_, "【参考提交丢弃】generation=%llu 因规划地图变化或过期而丢弃，等待重规划。",
      static_cast<unsigned long long>(map_snapshot->generation));
    fail(ats_navigation_interfaces::msg::PlannerStatus::FAILURE_SNAPSHOT_CHANGED,
      map_snapshot->generation);
    return;
  }
  mapless_consecutive_rejects_ = 0;
  if (committed_for_start) {
    const double plan_ms = (now() - plan_begin_time).seconds() * 1000.0;
    const double plan_wall_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - plan_wall_begin).count();
    const double start_gap = std::hypot(
      start.pose.position.x - measured_start_x, start.pose.position.y - measured_start_y);
    RCLCPP_INFO(
      get_logger(),
      "【重规划起点】目标=%llu 请求=%llu source=%s reason=%s frame_ok=%d elapsed=%.3f "
      "progress=%.3f lag=%.3f t_ref=%.3f origin_delay=%.3f deviation=%.3f plan_lead=%.3f "
      "deviation_max=%.3f measured=(%.3f, %.3f) start=(%.3f, %.3f, yaw=%.3f) start_gap=%.3f "
      "v=(%.3f, %.3f) a=(%.3f, %.3f) plan_ms=%.1f plan_wall_ms=%.1f",
      static_cast<unsigned long long>(goal_id),
      static_cast<unsigned long long>(plan_request_sequence),
      replan_start.source == ReplanStartSource::kCommitted ? "committed" : "measured",
      replanStartReasonName(replan_start.reason), replan_frame_matches ? 1 : 0,
      replan_elapsed_sec, replan_start.progress, replan_elapsed_sec - replan_start.progress,
      replan_start.t_ref, remaining_origin_delay, replan_start.deviation,
      replan_start_params_.plan_lead_sec, replan_start_params_.deviation_max_m,
      measured_start_x, measured_start_y, start.pose.position.x, start.pose.position.y,
      tf2::getYaw(start.pose.orientation), start_gap, replan_start.vx, replan_start.vy,
      replan_start.ax, replan_start.ay, plan_ms, plan_wall_ms);
  }
  if (marker_pub_ && marker_pub_->get_subscription_count() > 0) {
    // Marker publication follows the immutable-snapshot commit, so the red
    // curve is exactly the safety-validated reference handed to MPC.
    marker_pub_->publish(visualizer_.buildMarkers(
      selected_trace.preprocessed_guide, reference, safety));
  }

  std::ostringstream durations;
  durations.setf(std::ios::fixed);
  durations.precision(3);
  for (std::size_t index = 0; index < quality.segment_durations.size(); ++index) {
    if (index > 0U) {durations << ',';}
    durations << quality.segment_durations[index];
  }
  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), log_throttle_ms_,
    "【规划完成】planned generation=%llu snapshot_publication=%llu "
    "raw_points=%zu preprocessed_points=%zu esdf_refined_points=%zu reference_points=%zu "
    "length=%.2f time=%.2f collisions=%zu footprint_collisions=%zu swept_collisions=%zu "
    "collision_indices=%s occupancy_digest=%s content_digest=%s grid_topic=%s validation_frame=%s "
    "fallback=%d local_repair=%d optimization_failure_reason=%s escape_prefix_end=%zu "
    "expanded=%d yaw_authority=%u center_clearance=%.3f footprint_clearance=%.3f "
    "length_ratio=%.3f lateral=%.3f curvature_max=%.3f curvature_p95=%.3f turn=%.3f "
    "curvature_tv=%.3f curvature_sign_changes=%zu local_scaled=%d uniform_scaled=%d "
    "peak_v=%.3f peak_a=%.3f peak_j=%.3f solver_wall_ms=%.3f seed_scale=%.2f "
    "joint_pieces=%d joint_iterations=%d joint_evaluations=%d joint_termination=%s "
    "joint_cost=%.3f->%.3f joint_wall_ms=%.3f joint_satisfied=%d joint_center_violation=%.3f "
    "joint_footprint_violation=%.3f joint_guide_excess=%.3f joint_v_excess=%.3f "
    "joint_a_excess=%.3f joint_lat_excess=%.3f segment_durations=[%s]",
    static_cast<unsigned long long>(map_snapshot->generation),
    static_cast<unsigned long long>(map_publication_sequence), search_result.path.poses.size(),
    selected_trace.preprocessed_guide.poses.size(), selected_trace.esdf_refined_guide.poses.size(),
    reference.points.size(), reference.totalLength(), reference.totalTime(), safety.collisions.size(),
    quality.footprint_collision_count, quality.swept_collision_count,
    telemetry.gate_collision_indices.c_str(),
    telemetry.occupancy_digest.c_str(), telemetry.content_digest.c_str(), telemetry.grid_topic.c_str(),
    telemetry.validation_frame.c_str(),
    esdf_fallback_used ? 1 : 0, local_repair_used ? 1 : 0,
    selected_trace.failure_reason.empty() ? "none" : selected_trace.failure_reason.c_str(),
    escape_decision.prefix_end,
    search_result.expanded_nodes, static_cast<unsigned int>(yaw_authority),
    quality.minimum_center_clearance, quality.minimum_footprint_clearance, quality.length_ratio,
    quality.max_lateral_deviation, quality.max_geometric_curvature,
    quality.p95_geometric_curvature, quality.total_turning_angle,
    quality.curvature_total_variation, quality.curvature_sign_changes,
    selected_trace.local_time_scaled ? 1 : 0, selected_trace.uniform_time_scaled ? 1 : 0,
    quality.peak_velocity, quality.peak_acceleration, quality.peak_jerk,
    selected_trace.solver_wall_time_ms, selected_trace.seed_scale,
    selected_trace.joint_piece_count,
    selected_trace.joint_iterations, selected_trace.joint_evaluations,
    selected_trace.joint_termination.empty() ? "none" : selected_trace.joint_termination.c_str(),
    selected_trace.joint_initial_cost, selected_trace.joint_final_cost,
    selected_trace.joint_wall_time_ms, selected_trace.joint_constraints_satisfied ? 1 : 0,
    selected_trace.joint_max_center_violation, selected_trace.joint_max_footprint_violation,
    selected_trace.joint_max_guide_excess, selected_trace.joint_max_velocity_excess,
    selected_trace.joint_max_acceleration_excess,
    selected_trace.joint_max_lateral_excess, durations.str().c_str());
}

}  // namespace minco_planner
