import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_chassis_from_params(params_path: str, chassis_arg: str, chassis_params_arg: str):
    chassis = (chassis_arg or "").strip().lower()
    if not chassis:
        raw = {}
        if params_path and os.path.isfile(params_path):
            with open(params_path, "r", encoding="utf-8") as handle:
                raw = yaml.safe_load(handle) or {}
        chassis = str(
            ((raw.get("chassis_profile") or {}).get("ros__parameters") or {}).get("chassis_type", "")
        ).strip().lower()
    if chassis not in ("swerve", "omni_x"):
        raise ValueError(
            f"chassis_type must be 'swerve' or 'omni_x' (configured in {params_path!r} "
            f"under chassis_profile.ros__parameters.chassis_type), got {chassis!r}"
        )
    cp_file = (chassis_params_arg or "").strip()
    if not cp_file and params_path:
        sibling = os.path.join(os.path.dirname(params_path), f"chassis_{chassis}.yaml")
        if os.path.isfile(sibling):
            cp_file = sibling
    if not cp_file:
        try:
            candidate = os.path.join(
                get_package_share_directory("ats_sentry_bringup"), "params", f"chassis_{chassis}.yaml"
            )
            if os.path.isfile(candidate):
                cp_file = candidate
        except Exception:
            pass
    return chassis, cp_file


def _load_nav_defaults(pkg_dir):
    cfg_path = os.path.join(pkg_dir, "config", "launch_defaults.yaml")
    with open(cfg_path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}
    merged = {}
    for section in ("common", "localization", "auto_mapping"):
        for k, v in (raw.get(section) or {}).items():
            merged[str(k)] = str(v)
    return merged, (raw.get("lidar_mount") or {})


def generate_launch_description():
    bringup_dir = get_package_share_directory("ats_nav_bringup")
    defaults, lidar_mount_cfg = _load_nav_defaults(bringup_dir)
    chassis_height = lidar_mount_cfg["chassis"]["loam_base_frame_height"]
    gimbal_height = lidar_mount_cfg["gimbal"]["loam_base_frame_height"]
    omni_gimbal_height = lidar_mount_cfg.get("omni_x_gimbal", lidar_mount_cfg["gimbal"])["loam_base_frame_height"]
    namespace = LaunchConfiguration("namespace")
    chassis_type = LaunchConfiguration("chassis_type")
    chassis_params_file = LaunchConfiguration("chassis_params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_identified_odometry = LaunchConfiguration("use_identified_odometry")
    lidar_mount_mode = LaunchConfiguration("lidar_mount_mode")
    gimbal_use_base_footprint_odom = LaunchConfiguration("gimbal_use_base_footprint_odom")
    chassis_transform_linear_with_big_yaw = LaunchConfiguration(
        "chassis_transform_linear_with_big_yaw"
    )
    mapping_tolerance = ParameterValue(IfElseSubstitution(
        LaunchConfiguration("mapping_mode"),
        LaunchConfiguration("mapping_goal_position_tolerance"),
        LaunchConfiguration("localization_goal_position_tolerance")), value_type=float)
    mapping_control_tolerance = ParameterValue(IfElseSubstitution(
        LaunchConfiguration("mapping_mode"),
        LaunchConfiguration("mapping_control_position_tolerance"),
        LaunchConfiguration("localization_control_position_tolerance")), value_type=float)
    mapping_yaw_tolerance = ParameterValue(IfElseSubstitution(
        LaunchConfiguration("mapping_mode"),
        LaunchConfiguration("mapping_goal_yaw_tolerance"),
        LaunchConfiguration("localization_goal_yaw_tolerance")), value_type=float)
    goal_admission_pos_tolerance = ParameterValue(IfElseSubstitution(
        LaunchConfiguration("mapping_mode"),
        LaunchConfiguration("mapping_goal_admission_position_tolerance"),
        LaunchConfiguration("localization_goal_admission_position_tolerance")), value_type=float)
    goal_admission_pos_step = ParameterValue(IfElseSubstitution(
        LaunchConfiguration("mapping_mode"),
        LaunchConfiguration("mapping_goal_admission_position_step"),
        LaunchConfiguration("localization_goal_admission_position_step")), value_type=float)
    active_nav_frame = PythonExpression([
        "'base_footprint' if ('", lidar_mount_mode, "'.lower() == 'gimbal' and '",
        gimbal_use_base_footprint_odom, "'.lower() == 'true') else 'gimbal_yaw_odom'",
    ])
    loam_base_frame_height = ParameterValue(
        PythonExpression([
            f"{omni_gimbal_height} if ('", lidar_mount_mode, "'.lower() == 'gimbal' and '",
            chassis_type, f"'.lower() == 'omni_x') else ({gimbal_height} if '", lidar_mount_mode,
            f"'.lower() == 'gimbal' else {chassis_height})",
        ]),
        value_type=float,
    )
    sensor_publish_robot_base_tf = ParameterValue(
        PythonExpression([
            "not ('", lidar_mount_mode, "'.lower() == 'gimbal' and '",
            gimbal_use_base_footprint_odom, "'.lower() == 'true')",
        ]),
        value_type=bool,
    )
    params_file = LaunchConfiguration("params_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_respawn = LaunchConfiguration("use_respawn")
    launch_fake_vel_transform = LaunchConfiguration("launch_fake_vel_transform")
    launch_chassis_vel_transform = LaunchConfiguration("launch_chassis_vel_transform")
    fake_vel_output_topic = LaunchConfiguration("fake_vel_output_topic")
    chassis_vel_input_topic = LaunchConfiguration("chassis_vel_input_topic")
    mpc_cmd_vel_topic = LaunchConfiguration("mpc_cmd_vel_topic")
    chassis_vel_output_topic = LaunchConfiguration("chassis_vel_output_topic")
    launch_cmd_vel_arbiter = LaunchConfiguration("launch_cmd_vel_arbiter")
    require_serial_link = LaunchConfiguration("require_serial_link")
    require_gimbal_status = LaunchConfiguration("require_gimbal_status")
    log_level = LaunchConfiguration("log_level")
    launch_terrain_analysis = LaunchConfiguration("launch_terrain_analysis")

    declarations = [
        DeclareLaunchArgument("mapping_mode", default_value=defaults["mapping_mode"]),
        DeclareLaunchArgument("mapping_goal_position_tolerance", default_value=defaults["mapping_goal_position_tolerance"]),
        DeclareLaunchArgument("localization_goal_position_tolerance", default_value=defaults["localization_goal_position_tolerance"]),
        DeclareLaunchArgument("mapping_control_position_tolerance", default_value=defaults["mapping_control_position_tolerance"]),
        DeclareLaunchArgument("localization_control_position_tolerance", default_value=defaults["localization_control_position_tolerance"]),
        DeclareLaunchArgument("mapping_goal_yaw_tolerance", default_value=defaults["mapping_goal_yaw_tolerance"]),
        DeclareLaunchArgument("localization_goal_yaw_tolerance", default_value=defaults["localization_goal_yaw_tolerance"]),
        DeclareLaunchArgument("mapping_goal_admission_position_tolerance", default_value=defaults["mapping_goal_admission_position_tolerance"]),
        DeclareLaunchArgument("localization_goal_admission_position_tolerance", default_value=defaults["localization_goal_admission_position_tolerance"]),
        DeclareLaunchArgument("mapping_goal_admission_position_step", default_value=defaults["mapping_goal_admission_position_step"]),
        DeclareLaunchArgument("localization_goal_admission_position_step", default_value=defaults["localization_goal_admission_position_step"]),
        DeclareLaunchArgument("use_identified_odometry", default_value=defaults["use_identified_odometry"]),
        DeclareLaunchArgument("namespace", default_value=defaults["namespace"]),
        DeclareLaunchArgument(
            "chassis_type",
            default_value="",
            description="Optional override ('swerve' or 'omni_x'); empty reads chassis_profile.chassis_type from params_file.",
        ),
        DeclareLaunchArgument(
            "chassis_params_file",
            default_value="",
            description="Optional override; empty auto-resolves chassis_<chassis_type>.yaml alongside params_file.",
        ),
        DeclareLaunchArgument("use_sim_time", default_value=defaults["use_sim_time"]),
        DeclareLaunchArgument("params_file", description="Root-owned node parameter YAML path"),
        DeclareLaunchArgument("use_robot_state_pub", default_value=defaults["use_robot_state_pub"]),
        DeclareLaunchArgument("use_respawn", default_value=defaults["use_respawn"]),
        DeclareLaunchArgument(
            "lidar_mount_mode",
            default_value="chassis",
            description="LiDAR mount mode: 'chassis' (fixed on chassis) or 'gimbal' (mounted on big yaw).",
        ),
        DeclareLaunchArgument(
            "gimbal_use_base_footprint_odom",
            default_value="True",
            description="In gimbal mode, output odometry/localization in base_footprint (chassis frame) and disable linear big_yaw rotation.",
        ),
        DeclareLaunchArgument("launch_fake_vel_transform", default_value="False"),
        DeclareLaunchArgument(
            "launch_chassis_vel_transform",
            default_value=PythonExpression([
                "'True' if '", lidar_mount_mode, "'.lower() == 'gimbal' else 'False'",
            ]),
        ),
        DeclareLaunchArgument(
            "chassis_transform_linear_with_big_yaw",
            default_value=PythonExpression([
                "'True' if ('", lidar_mount_mode, "'.lower() == 'gimbal' and '",
                gimbal_use_base_footprint_odom, "'.lower() != 'true') else 'False'",
            ]),
        ),
        DeclareLaunchArgument(
            "mpc_cmd_vel_topic",
            default_value=IfElseSubstitution(
                launch_fake_vel_transform,
                "/cmd_vel/autonomy_raw",
                IfElseSubstitution(launch_chassis_vel_transform, "/cmd_vel/autonomy_gimbal", "/cmd_vel/autonomy"),
            ),
        ),
        DeclareLaunchArgument(
            "fake_vel_output_topic",
            default_value=IfElseSubstitution(
                launch_chassis_vel_transform, "/cmd_vel/autonomy_gimbal", "/cmd_vel/autonomy"
            ),
        ),
        DeclareLaunchArgument(
            "chassis_vel_input_topic",
            default_value=IfElseSubstitution(
                launch_fake_vel_transform, "/cmd_vel/autonomy_gimbal", mpc_cmd_vel_topic
            ),
        ),
        DeclareLaunchArgument(
            "chassis_vel_output_topic",
            default_value=defaults["chassis_vel_output_topic"],
        ),
        DeclareLaunchArgument("launch_cmd_vel_arbiter", default_value=defaults["launch_cmd_vel_arbiter"]),
        DeclareLaunchArgument(
            "require_serial_link",
            default_value=IfElseSubstitution(use_robot_state_pub, "False", "True"),
        ),
        DeclareLaunchArgument("require_gimbal_status", default_value=defaults["require_gimbal_status"]),
        DeclareLaunchArgument("log_level", default_value=defaults["log_level"]),
        DeclareLaunchArgument(
            "launch_terrain_analysis",
            default_value=defaults["launch_terrain_analysis"],
            description="Start terrain_analysis; only the near field of /terrain_map_ext uses it.",
        ),
        # 可选运动学/小陀螺覆盖（留空时沿用 node_params.yaml + chassis_*.yaml，全部采用 ROS REP-103 国际单位 SI）。
        DeclareLaunchArgument("max_linear_speed", default_value="", description="Optional linear speed cap [m/s]."),
        DeclareLaunchArgument("max_linear_accel", default_value="", description="Optional linear acceleration cap [m/s^2]."),
        DeclareLaunchArgument("max_angular_z", default_value="", description="Optional angular velocity cap [rad/s]."),
        DeclareLaunchArgument("max_angular_accel", default_value="", description="Optional angular acceleration cap [rad/s^2]."),
        DeclareLaunchArgument("spin_enabled", default_value="", description="Optional moving spin switch [true|false]."),
        DeclareLaunchArgument("spin_rate", default_value="", description="Optional moving spin target rate [rad/s]."),
        DeclareLaunchArgument("idle_spin_enabled", default_value="", description="Optional static idle spin switch [true|false]."),
        DeclareLaunchArgument("idle_spin_rate", default_value="", description="Optional static idle spin rate [rad/s]."),
    ]

    common = {
        "use_sim_time": use_sim_time,
    }
    # /terrain_map 只进 terrain_analysis_ext 的 4 m 近域点云 /terrain_map_ext（slam_launch.py 的
    # pointcloud_to_laserscan 与 RViz 在用，slam_launch.py 目前没有入口引用），/traversability_grid
    # 由 terrain_analysis_ext 自己的体素统计算出、不读它，所以导航默认不启动。
    terrain = Node(
        package="terrain_analysis", executable="terrainAnalysis", name="terrain_analysis",
        namespace=namespace, condition=IfCondition(launch_terrain_analysis), output="screen",
        respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, common], arguments=["--ros-args", "--log-level", log_level],
    )
    terrain_ext = Node(
        package="terrain_analysis_ext", executable="terrainAnalysisExt", name="terrain_analysis_ext",
        namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, common], arguments=["--ros-args", "--log-level", log_level],
    )
    base_link_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="static_transform_publisher_base_footprint_to_base_link",
        namespace=namespace, condition=UnlessCondition(use_robot_state_pub), output="screen",
        arguments=["--x", "0.0", "--y", "0.0", "--z", "0.0", "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0", "--frame-id", "base_footprint", "--child-frame-id", "base_link"],
    )
    fake_yaw_tf = Node(
        package="tf2_ros", executable="static_transform_publisher", name="static_transform_publisher_fake_yaw_compat",
        namespace=namespace, condition=UnlessCondition(launch_fake_vel_transform), output="screen",
        arguments=["--frame-id", "gimbal_yaw_odom", "--child-frame-id", "gimbal_yaw_fake"],
    )
    # 实车保持两个独立进程。试过放进同一个容器开 intra-process：Humble 的 component_container_isolated
    # 收到 SIGINT/SIGTERM 不退出（launch 关闭要等约 10 s 被 SIGKILL），容器 respawn 后
    # LoadComposableNodes 不会重新执行、两个组件都不在，定位链断掉；component_container_mt
    # 开 intra-process 实测 /sensor_scan 每 59 帧少 4~21 帧；单线程 component_container 下
    # sensor_scan_generation 逐帧最长 0.5 s 的动态 TF 查询会拖住 loam_interface。
    # 仿真（ats_mujoco_sim lio_launch.py、gazebo ats_gazebo_nav.launch.py）base_frame 为空、没有逐帧阻塞查询，
    # 用单线程容器加 intra-process。
    loam = Node(
        package="loam_interface", executable="loam_interface_node", name="loam_interface",
        namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, common, {
            "use_identified_odometry": use_identified_odometry,
            "base_frame_height": loam_base_frame_height,
        }], arguments=["--ros-args", "--log-level", log_level],
    )
    scan_generation = Node(
        package="sensor_scan_generation", executable="sensor_scan_generation_node", name="sensor_scan_generation",
        namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, common, {
            "use_identified_odometry": use_identified_odometry,
            "odometry_output_frame": active_nav_frame,
            "publish_robot_base_tf": sensor_publish_robot_base_tf,
            "publish_base_frame_tf": True,
        }], arguments=["--ros-args", "--log-level", log_level],
    )
    fake_transform = Node(
        package="fake_vel_transform", executable="fake_vel_transform_node", name="fake_vel_transform",
        namespace=namespace, condition=IfCondition(launch_fake_vel_transform), output="screen",
        respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, {
            "use_sim_time": use_sim_time,
            "input_cmd_vel_topic": mpc_cmd_vel_topic,
            "output_cmd_vel_topic": fake_vel_output_topic,
        }], arguments=["--ros-args", "--log-level", log_level],
    )
    cmd_vel_arbiter = Node(
        package="ats_cmd_vel_arbiter", executable="cmd_vel_arbiter_node", name="cmd_vel_arbiter",
        namespace=namespace, condition=IfCondition(launch_cmd_vel_arbiter), output="screen",
        respawn=use_respawn, respawn_delay=2.0,
        parameters=[params_file, {
            "use_sim_time": use_sim_time,
            "require_serial_link": require_serial_link,
        }],
        arguments=["--ros-args", "--log-level", log_level],
    )
    def _make_chassis_aware_nav_nodes(context):
        lc = context.launch_configurations
        cp_file = chassis_params_file.perform(context).strip()
        base_params = [params_file] + ([cp_file] if cp_file else [])

        def _opt_float(key):
            raw = lc.get(key, "").strip()
            return float(raw) if raw else None

        def _opt_bool(key):
            raw = lc.get(key, "").strip().lower()
            if raw in ("true", "1"):
                return True
            if raw in ("false", "0"):
                return False
            return None

        max_lin_v = _opt_float("max_linear_speed")
        max_lin_a = _opt_float("max_linear_accel")
        max_ang_v = _opt_float("max_angular_z")
        max_ang_a = _opt_float("max_angular_accel")
        spin_en = _opt_bool("spin_enabled")
        spin_r = _opt_float("spin_rate")
        idle_spin_en = _opt_bool("idle_spin_enabled")
        idle_spin_r = _opt_float("idle_spin_rate")

        chassis_overrides = {
            "use_sim_time": use_sim_time,
            "input_cmd_vel_topic": chassis_vel_input_topic,
            "output_cmd_vel_topic": chassis_vel_output_topic,
            "transform_linear_with_big_yaw": ParameterValue(
                chassis_transform_linear_with_big_yaw, value_type=bool
            ),
        }
        if max_lin_v is not None:
            chassis_overrides["max_linear_speed"] = max_lin_v
        if max_lin_a is not None:
            chassis_overrides["max_linear_accel"] = max_lin_a
        if max_ang_v is not None:
            chassis_overrides["max_angular_speed"] = max_ang_v
        if max_ang_a is not None:
            chassis_overrides["max_angular_accel"] = max_ang_a
        chassis_transform = Node(
            package="sentry_chassis_vel_transform", executable="chassis_vel_transform_node", name="chassis_vel_transform",
            namespace=namespace, condition=IfCondition(launch_chassis_vel_transform), output="screen",
            respawn=use_respawn, respawn_delay=2.0,
            parameters=base_params + [chassis_overrides],
            arguments=["--ros-args", "--log-level", log_level],
        )

        minco_overrides = {
            "use_sim_time": use_sim_time,
            "robot_frame": active_nav_frame,
            # Admitted endpoint offset + controller error must stay within
            # the manager's original mapping success region.
            "goal_admission_position_tolerance": goal_admission_pos_tolerance,
            "goal_admission_position_step": goal_admission_pos_step,
        }
        if max_lin_v is not None:
            minco_overrides["reference_speed"] = max_lin_v
            minco_overrides["max_velocity"] = max_lin_v
        if max_lin_a is not None:
            minco_overrides["max_acceleration"] = max_lin_a
            minco_overrides["max_lateral_acceleration"] = max_lin_a
        if max_ang_v is not None:
            minco_overrides["yaw_rate_limit"] = max_ang_v
        if max_ang_a is not None:
            minco_overrides["yaw_acceleration_limit"] = max_ang_a
            minco_overrides["spin_angular_accel"] = max_ang_a
        if spin_en is not None:
            minco_overrides["spin_enabled"] = spin_en
        if spin_r is not None:
            minco_overrides["spin_rate"] = spin_r
        minco_node = Node(
            package="minco_planner", executable="minco_planner_node", name="minco_planner",
            namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
            parameters=base_params + [minco_overrides],
            arguments=["--ros-args", "--log-level", log_level],
        )

        gm_overrides = {
            "use_sim_time": use_sim_time,
            "goal_position_tolerance": mapping_tolerance,
            "require_gimbal_status": require_gimbal_status,
        }
        if idle_spin_en is not None:
            gm_overrides["idle_spin_enabled"] = idle_spin_en
        if idle_spin_r is not None:
            gm_overrides["idle_spin_rate"] = idle_spin_r
        goal_manager_node = Node(
            package="ats_goal_manager", executable="ats_goal_manager_node", name="ats_goal_manager",
            namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
            parameters=base_params + [gm_overrides],
            arguments=["--ros-args", "--log-level", log_level],
        )

        mpc_overrides = {
            "use_sim_time": use_sim_time,
            "goal_position_tolerance": mapping_control_tolerance,
            "goal_yaw_tolerance": mapping_yaw_tolerance,
            "command_topic": mpc_cmd_vel_topic,
            "execution_command_topic": "/planner/execution_command",
            "require_gimbal_status": require_gimbal_status,
        }
        if max_lin_v is not None:
            mpc_overrides["max_vx"] = max_lin_v
            mpc_overrides["max_vy"] = max_lin_v
        if max_lin_a is not None:
            mpc_overrides["max_ax"] = max_lin_a
            mpc_overrides["max_ay"] = max_lin_a
        if max_ang_v is not None:
            mpc_overrides["max_wz"] = max_ang_v
        if max_ang_a is not None:
            mpc_overrides["max_awz"] = max_ang_a
        mpc_node = Node(
            package="ats_swerve_mpc", executable="ats_swerve_mpc_node", name="ats_swerve_mpc",
            namespace=namespace, output="screen", respawn=use_respawn, respawn_delay=2.0,
            parameters=base_params + [mpc_overrides],
            arguments=["--ros-args", "--log-level", log_level],
        )
        return [chassis_transform, minco_node, goal_manager_node, mpc_node]

    chassis_aware_nav = OpaqueFunction(function=_make_chassis_aware_nav_nodes)

    def _apply_resolved_chassis(context):
        chassis, cp_file = _resolve_chassis_from_params(
            params_file.perform(context),
            chassis_type.perform(context),
            chassis_params_file.perform(context),
        )
        return [
            SetLaunchConfiguration("chassis_type", chassis),
            SetLaunchConfiguration("chassis_params_file", cp_file),
        ]

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"))
    ld.add_action(SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"))
    for declaration in declarations:
        ld.add_action(declaration)
    ld.add_action(OpaqueFunction(function=_apply_resolved_chassis))
    for action in (base_link_tf, fake_yaw_tf, terrain, terrain_ext, loam, scan_generation,
                   fake_transform, cmd_vel_arbiter, chassis_aware_nav):
        ld.add_action(action)
    return ld
