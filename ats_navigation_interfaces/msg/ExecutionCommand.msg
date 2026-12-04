# This is the sole execution authorization consumed by the MPC.  A DDS sample
# atomically carries the authorization mode, identity, versions, and reference.
std_msgs/Header header
uint8 MODE_STOP=0
uint8 MODE_EXECUTE=1
# Controlled in-place idle spin authorized in open known-free space (kIdle/kSucceeded).
uint8 MODE_IDLE_SPIN=2
uint8 mode
# Requested body +z angular velocity [rad/s] (ROS REP-103 CCW positive) when mode==MODE_IDLE_SPIN.
float64 idle_spin_rate
# Monotonic steady-clock token generated once per Goal Manager process. A new
# incarnation must first publish MODE_STOP before consumers accept its commands.
uint64 manager_incarnation
# Strictly monotonic within manager_incarnation. Consumers reject stale commands.
uint64 command_sequence
# P4 correlation fields. Before the end-to-end migration they remain zero and
# consumers retain the P3 authorization rule. P4 serial gating will require a
# nonzero planner incarnation, candidate sequence, and content digest.
uint64 planner_incarnation
uint64 planner_candidate_sequence
uint8[32] candidate_content_digest
uint64 goal_id
uint64 localization_epoch
# MINCO local immutable PlanningMapSnapshot generation.
uint64 map_generation
# Adapter PlanningMapStatus publication sequence.
uint64 map_publication_sequence
uint8 FAILURE_NONE=0
uint8 FAILURE_INVALID_GOAL=1
uint8 FAILURE_MAP_UNREADY=2
uint8 FAILURE_START_TF=3
uint8 FAILURE_GOAL_TF=4
uint8 FAILURE_START_OR_GOAL_OCCUPIED=5
uint8 FAILURE_NO_PATH=6
uint8 FAILURE_OPTIMIZER=7
uint8 FAILURE_FOOTPRINT=8
uint8 FAILURE_REPAIR=9
uint8 FAILURE_REFERENCE_TF=10
uint8 FAILURE_SNAPSHOT_CHANGED=11
uint8 FAILURE_RUNTIME_UNSAFE=12
uint8 failure_reason
# The yaw authority is part of the execution lease, never a separate Bool.
uint8 YAW_AUTHORITY_HOLD_SAFE_STOP=0
uint8 YAW_AUTHORITY_GIMBAL_COMPENSATED=1
uint8 YAW_AUTHORITY_BODY_YAW_FOLLOW=2
# 小陀螺：云台补偿，底盘按参考 yaw_rate 边平移边自旋（见 minco_planner 的 SpinPolicy）。
uint8 YAW_AUTHORITY_SPIN=3
uint8 yaw_authority
bool requires_gimbal_lock
# The exact protected mode request acknowledged for this EXECUTE reference.
uint64 gimbal_request_sequence
# Monotonic feedback sequence that Goal Manager validated after that request.
uint64 gimbal_feedback_sequence
nav_msgs/Path reference
# Final whole-reference footprint validation performed by Goal Manager. These
# fields are separate from the MINCO provenance above: a candidate can be
# revalidated on a newer immutable snapshot. Zero means no snapshot certificate
# (legacy profiles / STOP), never an implicit certificate for map_publication_sequence.
uint64 validation_map_publication_sequence
uint64 validation_map_source_generation
# Exact rigid transform used for that validation, including roll/pitch and z.
# parent = validation snapshot frame; child = reference frame. Same-frame
# validation carries an explicit identity transform. Heartbeats preserve it.
geometry_msgs/TransformStamped validation_from_reference
# O2 analytical derivative payload in reference.header.frame_id (SI units: m/s,
# m/s^2, rad/s). Empty arrays preserve legacy Path finite-difference fallback;
# when populated, every array must match reference.poses.size() and be finite.
float64[] reference_vx
float64[] reference_vy
float64[] reference_ax
float64[] reference_ay
float64[] reference_yaw_rate
# True only when reference terminates at an online rolling/mapless local subgoal
# inside the known-free window rather than the action's final goal.
bool is_partial_subgoal
# True when a local receding-horizon MINCO prefix was C2-spliced onto a safe
# continuation/committed tail so Goal Manager can roll the horizon smoothly.
bool has_spliced_tail
