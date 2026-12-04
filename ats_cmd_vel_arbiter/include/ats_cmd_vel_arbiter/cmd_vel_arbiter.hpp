// Copyright 2026 ATS 2026 Sentry Project
//
// 速度源仲裁纯逻辑：不碰 ROS、不碰串口。
// 只决定哪一个 Twist 可以成为 `/cmd_vel/selected` 的内容。
//
// 硬性契约：
//  1. 新鲜手动源优先。
//  2. 手动超时后不得复活旧手动命令；只允许输出零，或回收到当前仍合法的自动源。
//  3. 自动源必须有新鲜 ExecutionCommand 授权，且授权按 execution_command_timeout 自动过期。
//  4. ExecutionCommand 以 manager_incarnation 和 command_sequence 共同防重放；
//     新 incarnation 必须先用新鲜 MODE_STOP 接管旧租约。
//  5. 手动源不要求 ExecutionCommand。
//  6. 急停对两源立即归零。
//  7. 下位机链路失效对两源立即归零。
//  8. 各源超过自身 timeout 视为无效，不得使用超时样本。

#ifndef ATS_CMD_VEL_ARBITER__CMD_VEL_ARBITER_HPP_
#define ATS_CMD_VEL_ARBITER__CMD_VEL_ARBITER_HPP_

#include <chrono>
#include <cstdint>
#include <optional>

namespace ats_cmd_vel_arbiter
{

enum class CmdVelSource : uint8_t {
  NONE = 0,
  MANUAL = 1,
  AUTO = 2,
};

enum class CmdVelArbiterReason : uint8_t {
  ZERO_NO_SOURCE = 0,
  MANUAL_FRESH = 1,
  AUTO_AUTHORIZED = 2,
  MANUAL_TIMEOUT = 3,
  AUTO_UNAUTHORIZED = 4,
  AUTO_TIMEOUT = 5,
  EMERGENCY_STOP = 6,
  LINK_DOWN = 7,
};

struct CmdVelArbiterConfig
{
  std::chrono::milliseconds manual_timeout{300};
  std::chrono::milliseconds auto_timeout{300};
  std::chrono::milliseconds execution_command_timeout{500};
  /// 允许跨进程 /clock 抖动导致的微小未来时间戳容差；超出仍按非法未来样本拒绝。
  std::chrono::milliseconds execution_command_future_tolerance{50};
  /// `/serial/link_up` heartbeat 超时。无样本或超龄都必须按链路失效归零。
  std::chrono::milliseconds link_timeout{300};
  std::chrono::milliseconds map_ready_timeout{5000};
  /// 同一 epoch 内更新的 generation REFERENCE_READY 后，旧授权最多再保留这么久，等新
  /// generation 的 EXECUTE（报告 5.1.9 D）。0 = 立即撤销（旧行为）。
  std::chrono::milliseconds supersede_grace{0};
};

struct CmdVelSample
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  std::chrono::steady_clock::time_point stamp{};
  bool valid = false;
};

struct CmdVelArbiterOutput
{
  double vx = 0.0;
  double vy = 0.0;
  double wz = 0.0;
  CmdVelSource source = CmdVelSource::NONE;
  CmdVelArbiterReason reason = CmdVelArbiterReason::ZERO_NO_SOURCE;

  bool isZero() const { return vx == 0.0 && vy == 0.0 && wz == 0.0; }
};

class CmdVelArbiter
{
public:
  explicit CmdVelArbiter(const CmdVelArbiterConfig & config = CmdVelArbiterConfig())
  : config_(config)
  {
  }

  void setConfig(const CmdVelArbiterConfig & config) { config_ = config; }
  const CmdVelArbiterConfig & config() const { return config_; }

  void onManual(double vx, double vy, double wz, std::chrono::steady_clock::time_point now)
  {
    manual_.vx = vx;
    manual_.vy = vy;
    manual_.wz = wz;
    manual_.stamp = now;
    manual_.valid = true;
  }

  void onAuto(double vx, double vy, double wz, std::chrono::steady_clock::time_point now)
  {
    auto_.vx = vx;
    auto_.vy = vy;
    auto_.wz = wz;
    auto_.stamp = now;
    auto_.valid = true;
  }

  // PlannerStatus carries MINCO-local identity, never the map producer generation.
  void onPlannerStatus(
    uint64_t epoch, uint64_t generation, int64_t stamp_ns,
    bool reference_ready, bool failed, bool map_unready,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
  {
    if ((!reference_ready && !failed && !map_unready) ||
      epoch == 0 || generation == 0 || stamp_ns <= 0 ||
      epoch < planner_epoch_ ||
      (epoch == planner_epoch_ && generation < planner_generation_))
    {
      return;
    }
    const bool changed = epoch != planner_epoch_ || generation != planner_generation_;
    if (!changed && stamp_ns <= planner_status_stamp_ns_) {
      return;
    }
    if (changed) {
      // 换代宽限：只覆盖"同一 epoch、新 generation 已就绪、旧授权仍有效"这一种情形；
      // FAILED、MAP_UNREADY、epoch 变化照旧立即撤销。宽限已开始时不重置截止时刻，
      // 连续换代也不会让旧授权活得比一个宽限窗口更久。
      const bool grace = config_.supersede_grace.count() > 0 && reference_ready &&
        !failed && !map_unready && epoch == planner_epoch_ && auto_authorized_ &&
        has_execution_lease_;
      if (grace) {
        if (!supersede_deadline_) {
          supersede_deadline_ = now + config_.supersede_grace;
          superseded_generation_ = planner_generation_;
        }
      } else {
        rejectExecutionCommand();
      }
      planner_epoch_ = epoch;
      planner_generation_ = generation;
      planner_generation_usable_ = false;
      planner_generation_retired_ = false;
    }
    planner_status_stamp_ns_ = stamp_ns;
    if (failed || map_unready) {
      planner_generation_usable_ = false;
      planner_generation_retired_ = planner_generation_retired_ || map_unready;
      rejectExecutionCommand();
    } else if (reference_ready && !planner_generation_retired_) {
      planner_generation_usable_ = true;
      // Bind the ready lease to the identity that actually became usable. armLink
      // publishes ready before the first PlannerStatus, so onMapReady alone would
      // leave ready_lease_generation_ at 0 and skip retirement on expiry.
      ready_lease_generation_ = planner_generation_;
    }
  }

  void onMapReady(bool ready, std::chrono::steady_clock::time_point now)
  {
    // Even a recovery heartbeat must first notice an expired previous lease.
    // Retire only the identity that held authority under that lease; a newer
    // generation published while unready must not be permanently retired by the
    // recovery pulse (status alone still cannot resume without fresh auth).
    if (map_ready_ && !mapReady(now)) {
      map_ready_ = false;
      if (planner_generation_ == ready_lease_generation_) {
        retirePlannerGeneration();
      } else {
        planner_generation_usable_ = false;
        rejectExecutionCommand();
      }
    } else if (!ready) {
      retirePlannerGeneration();
    }
    has_map_ready_ = true;
    map_ready_ = ready;
    map_ready_stamp_ = now;
    if (ready) {
      ready_lease_generation_ = planner_generation_;
    }
  }

  /// age 是命令戳在到达时的年龄。租约从（now - age）起算，到期后即使 autonomy 持续刷新也必须归零。
  /// 拒绝命令必须撤销已有授权并清空自动源；防重放水位和手动源保持不变。
  /// 进程首次连接可接受新鲜 EXECUTE，以便 arbiter 重启后重新建立 DDS 状态；
  /// 已有 owner 时，新 manager_incarnation 只能由新鲜 MODE_STOP 接管。
  bool onExecutionCommand(
    uint8_t mode,
    uint64_t manager_incarnation,
    uint64_t sequence,
    uint64_t localization_epoch,
    uint64_t map_generation,
    std::chrono::nanoseconds age,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
  {
    const bool execute = mode == 1;
    const bool idle_spin = mode == 2;
    const bool active_motion = execute || idle_spin;
    const auto min_allowed_age =
      -std::chrono::duration_cast<std::chrono::nanoseconds>(
        config_.execution_command_future_tolerance);
    if (
      mode > 2 || manager_incarnation == 0 || sequence == 0 || age < min_allowed_age ||
      age > config_.execution_command_timeout)
    {
      return rejectExecutionCommand();
    }
    const auto effective_age = age.count() < 0 ? std::chrono::nanoseconds::zero() : age;
    if (!has_manager_incarnation_) {
      has_manager_incarnation_ = true;
      active_manager_incarnation_ = manager_incarnation;
      has_command_sequence_ = false;
    } else if (manager_incarnation < active_manager_incarnation_) {
      return rejectExecutionCommand();
    } else if (manager_incarnation > active_manager_incarnation_) {
      // A restarted manager's sequence starts from one. Its EXECUTE or IDLE_SPIN must not
      // reactivate an old lease before the restart STOP has invalidated it.
      if (active_motion) {
        return rejectExecutionCommand();
      }
      clearExecutionLease();
      invalidateAuto();
      active_manager_incarnation_ = manager_incarnation;
      has_command_sequence_ = false;
    }
    if (has_command_sequence_ && sequence <= last_command_sequence_) {
      return rejectExecutionCommand();
    }
    has_command_sequence_ = true;
    last_command_sequence_ = sequence;
    expireMapReady(now);
    expireSupersedeGrace(now);
    if (execute && supersede_deadline_ && auto_authorized_ &&
      localization_epoch == planner_epoch_ && map_generation == superseded_generation_ &&
      mapReady(now))
    {
      // Goal Manager 在提交新 generation 之前的心跳仍带旧 generation：不续租、不撤销，
      // 授权在宽限截止或新 generation 的 EXECUTE 到达时结算。
      return true;
    }
    if (execute && (!mapReady(now) || !planner_generation_usable_ ||
      localization_epoch == 0 || map_generation == 0 ||
      localization_epoch != planner_epoch_ || map_generation != planner_generation_))
    {
      // Consume the accepted command identity before checking map authorization.
      return rejectExecutionCommand();
    }
    if (idle_spin && (!mapReady(now) || localization_epoch == 0)) {
      return rejectExecutionCommand();
    }
    if (!active_motion) {
      clearExecutionLease();
      invalidateAuto();
      dual_map_execute_latched_ = false;
      idle_spin_latched_ = false;
    } else if (!emergency_stop_ && link_up_) {
      auto_authorized_ = true;
      has_execution_lease_ = true;
      execution_lease_stamp_ = now - effective_age;
      dual_map_execute_latched_ = false;
      idle_spin_latched_ = false;
      supersede_deadline_.reset();
    } else {
      // DualMap / idle-spin gate passed but estop/link blocked authorization. GM publishes
      // estop=false then EXECUTE/IDLE_SPIN in one critical section; DDS can deliver
      // the command first. Latch so estop clear can authorize without a second command.
      auto_authorized_ = false;
      has_execution_lease_ = false;
      dual_map_execute_latched_ = execute;
      idle_spin_latched_ = idle_spin;
      latched_execute_epoch_ = localization_epoch;
      latched_execute_generation_ = map_generation;
      latched_execute_stamp_ = now - effective_age;
    }
    return true;
  }

  void onEmergencyStop(
    bool active,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
  {
    emergency_stop_ = active;
    if (active) {
      clearExecutionLease();
      dual_map_execute_latched_ = false;
      idle_spin_latched_ = false;
      invalidateSources();
      return;
    }
    maybeAuthorizeLatchedExecute(now);
  }

  void onSerialLinkDown()
  {
    link_up_ = false;
    clearExecutionLease();
    dual_map_execute_latched_ = false;
    idle_spin_latched_ = false;
    invalidateSources();
  }


  /// DOWN->UP 的第一个心跳必须丢弃链路不可用期间缓存的两源和授权。
  /// 这也覆盖进程启动后第一个 UP：无心跳时收到的命令不能在链路后来可用时复活。
  void onSerialLinkUp(std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now())
  {
    if (!link_up_) {
      clearExecutionLease();
      invalidateSources();
      dual_map_execute_latched_ = false;
      idle_spin_latched_ = false;
    }
    has_link_heartbeat_ = true;
    last_link_stamp_ = now;
    link_up_ = true;
    maybeAuthorizeLatchedExecute(now);
  }

  /// 串口节点发布的 `/serial/link_up` 心跳。false 立即断链；true 只放开链路。
  void onLinkHealth(bool up, std::chrono::steady_clock::time_point now)
  {
    if (up) {
      onSerialLinkUp(now);
    } else {
      has_link_heartbeat_ = true;
      last_link_stamp_ = now;
      onSerialLinkDown();
    }
  }

  bool autoAuthorized() const { return auto_authorized_; }
  bool linkUp() const { return link_up_; }
  bool emergencyStop() const { return emergency_stop_; }

  CmdVelArbiterOutput tick(std::chrono::steady_clock::time_point now)
  {
    if (!has_link_heartbeat_) {
      link_up_ = false;
      return zero(CmdVelArbiterReason::LINK_DOWN);
    }
    if (config_.link_timeout.count() > 0) {
      const auto elapsed =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_link_stamp_);
      if (elapsed.count() < 0 || elapsed > config_.link_timeout) {
        onSerialLinkDown();
        has_link_heartbeat_ = false;
        return zero(CmdVelArbiterReason::LINK_DOWN);
      }
    }
    if (!link_up_) {
      return zero(CmdVelArbiterReason::LINK_DOWN);
    }
    if (emergency_stop_) {
      return zero(CmdVelArbiterReason::EMERGENCY_STOP);
    }
    expireExecutionLease(now);
    expireMapReady(now);
    expireSupersedeGrace(now);
    if (!mapReady(now)) {
      rejectExecutionCommand();
    }

    const bool manual_was_valid = manual_.valid;
    const bool auto_was_valid = auto_.valid;
    const bool manual_fresh = isFresh(manual_, config_.manual_timeout, now);
    const bool auto_fresh = isFresh(auto_, config_.auto_timeout, now);
    if (!manual_fresh) {
      manual_.valid = false;
    }
    if (!auto_fresh) {
      auto_.valid = false;
    }

    if (manual_fresh) {
      return fromSample(manual_, CmdVelSource::MANUAL, CmdVelArbiterReason::MANUAL_FRESH);
    }
    if (auto_fresh) {
      if (!auto_authorized_) {
        return zero(CmdVelArbiterReason::AUTO_UNAUTHORIZED);
      }
      return fromSample(auto_, CmdVelSource::AUTO, CmdVelArbiterReason::AUTO_AUTHORIZED);
    }
    if (manual_was_valid) {
      return zero(CmdVelArbiterReason::MANUAL_TIMEOUT);
    }
    if (auto_was_valid) {
      return zero(CmdVelArbiterReason::AUTO_TIMEOUT);
    }
    return zero(CmdVelArbiterReason::ZERO_NO_SOURCE);
  }

private:
  bool mapReady(std::chrono::steady_clock::time_point now) const
  {
    const auto age = now - map_ready_stamp_;
    return has_map_ready_ && map_ready_ && age >= std::chrono::steady_clock::duration::zero() &&
           age <= config_.map_ready_timeout;
  }

  void retirePlannerGeneration()
  {
    planner_generation_usable_ = false;
    planner_generation_retired_ = true;
    rejectExecutionCommand();
  }

  void expireMapReady(std::chrono::steady_clock::time_point now)
  {
    if (map_ready_ && !mapReady(now)) {
      map_ready_ = false;
      if (planner_generation_ == ready_lease_generation_) {
        retirePlannerGeneration();
      } else {
        planner_generation_usable_ = false;
        rejectExecutionCommand();
      }
    }
  }

  bool rejectExecutionCommand()
  {
    clearExecutionLease();
    invalidateAuto();
    supersede_deadline_.reset();
    return false;
  }

  /// 宽限到期且还没有新 generation 的 EXECUTE：与无宽限时一样撤销旧授权。
  void expireSupersedeGrace(std::chrono::steady_clock::time_point now)
  {
    if (supersede_deadline_ && now > *supersede_deadline_) {
      rejectExecutionCommand();
    }
  }

  static CmdVelArbiterOutput zero(CmdVelArbiterReason reason)
  {
    CmdVelArbiterOutput output;
    output.reason = reason;
    return output;
  }

  static CmdVelArbiterOutput fromSample(
    const CmdVelSample & sample, CmdVelSource source, CmdVelArbiterReason reason)
  {
    CmdVelArbiterOutput output;
    output.vx = sample.vx;
    output.vy = sample.vy;
    output.wz = sample.wz;
    output.source = source;
    output.reason = reason;
    return output;
  }

  static bool isFresh(
    const CmdVelSample & sample,
    std::chrono::milliseconds timeout,
    std::chrono::steady_clock::time_point now)
  {
    if (!sample.valid || timeout.count() <= 0) {
      return false;
    }
    const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - sample.stamp);
    return elapsed.count() >= 0 && elapsed <= timeout;
  }

  void invalidateSources()
  {
    manual_.valid = false;
    invalidateAuto();
  }

  void invalidateAuto()
  {
    auto_.valid = false;
  }

  void clearExecutionLease()
  {
    auto_authorized_ = false;
    has_execution_lease_ = false;
    supersede_deadline_.reset();
  }

  void maybeAuthorizeLatchedExecute(std::chrono::steady_clock::time_point now)
  {
    if ((!dual_map_execute_latched_ && !idle_spin_latched_) || emergency_stop_ || !link_up_) {
      return;
    }
    expireMapReady(now);
    if (dual_map_execute_latched_) {
      if (!mapReady(now) || !planner_generation_usable_ ||
        latched_execute_epoch_ == 0 || latched_execute_generation_ == 0 ||
        latched_execute_epoch_ != planner_epoch_ ||
        latched_execute_generation_ != planner_generation_)
      {
        dual_map_execute_latched_ = false;
        return;
      }
    } else if (!mapReady(now) || latched_execute_epoch_ == 0) {
      idle_spin_latched_ = false;
      return;
    }
    const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
      now - latched_execute_stamp_);
    if (age.count() < 0 || age > config_.execution_command_timeout) {
      dual_map_execute_latched_ = false;
      idle_spin_latched_ = false;
      return;
    }
    auto_authorized_ = true;
    has_execution_lease_ = true;
    execution_lease_stamp_ = latched_execute_stamp_;
    dual_map_execute_latched_ = false;
    idle_spin_latched_ = false;
  }


  void expireExecutionLease(std::chrono::steady_clock::time_point now)
  {
    if (!auto_authorized_) {
      return;
    }
    if (!has_execution_lease_) {
      auto_authorized_ = false;
      return;
    }
    const auto elapsed =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - execution_lease_stamp_);
    if (elapsed.count() < 0 || elapsed > config_.execution_command_timeout) {
      clearExecutionLease();
    }
  }

  CmdVelArbiterConfig config_;
  CmdVelSample manual_;
  CmdVelSample auto_;
  bool auto_authorized_ = false;
  bool emergency_stop_ = false;
  bool link_up_ = false;
  bool has_link_heartbeat_ = false;
  std::chrono::steady_clock::time_point last_link_stamp_{};
  bool has_command_sequence_ = false;
  uint64_t last_command_sequence_ = 0;
  bool has_manager_incarnation_ = false;
  uint64_t active_manager_incarnation_ = 0;
  bool has_execution_lease_ = false;
  std::chrono::steady_clock::time_point execution_lease_stamp_{};
  bool dual_map_execute_latched_ = false;
  bool idle_spin_latched_ = false;
  uint64_t latched_execute_epoch_ = 0;
  uint64_t latched_execute_generation_ = 0;
  std::chrono::steady_clock::time_point latched_execute_stamp_{};
  uint64_t planner_epoch_ = 0;
  uint64_t planner_generation_ = 0;
  uint64_t ready_lease_generation_ = 0;
  int64_t planner_status_stamp_ns_ = -1;
  bool planner_generation_usable_ = false;
  bool planner_generation_retired_ = false;
  std::optional<std::chrono::steady_clock::time_point> supersede_deadline_;
  uint64_t superseded_generation_ = 0;
  bool has_map_ready_ = false;
  bool map_ready_ = false;
  std::chrono::steady_clock::time_point map_ready_stamp_{};
};

}  // namespace ats_cmd_vel_arbiter

#endif  // ATS_CMD_VEL_ARBITER__CMD_VEL_ARBITER_HPP_
