import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PythonExpression, TextSubstitution
from launch_ros.actions import Node


def _resolve_chassis_from_params(params_path: str, chassis_arg: str, chassis_params_arg: str, assets_dir: str = ""):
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
    if not cp_file:
        sibling = os.path.join(os.path.dirname(params_path), f"chassis_{chassis}.yaml") if params_path else ""
        if sibling and os.path.isfile(sibling):
            cp_file = sibling
        elif assets_dir:
            cp_file = os.path.join(assets_dir, "params", f"chassis_{chassis}.yaml")
    return chassis, cp_file


def _load_nav_defaults(pkg_dir):
    cfg_path = os.path.join(pkg_dir, "config", "launch_defaults.yaml")
    with open(cfg_path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}
    merged = {}
    for section in ("common", "localization", "auto_mapping"):
        for k, v in (raw.get(section) or {}).items():
            merged[str(k)] = str(v)
    return merged


def _filtered_ld_library_path():
    blocked_entries = {"/opt/MVS/lib/64", "/opt/MVS/lib/32"}
    return ":".join(
        part for part in os.environ.get("LD_LIBRARY_PATH", "").split(":")
        if part and part not in blocked_entries
    )


def generate_launch_description():
    bringup_dir = get_package_share_directory("ats_nav_bringup")
    defaults = _load_nav_defaults(bringup_dir)
    assets_dir = LaunchConfiguration("assets_dir")
    launch_dir = os.path.join(bringup_dir, "launch")
    namespace = LaunchConfiguration("namespace")
    chassis_type = LaunchConfiguration("chassis_type")
    chassis_params_file = LaunchConfiguration("chassis_params_file")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_identified_odometry = LaunchConfiguration("use_identified_odometry")
    params_file = LaunchConfiguration("params_file")
    use_respawn = LaunchConfiguration("use_respawn")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    rviz_force_software = LaunchConfiguration("rviz_force_software")
    launch_joy_teleop = LaunchConfiguration("launch_joy_teleop")
    launch_small_gicp_relocalization = LaunchConfiguration("launch_small_gicp_relocalization")
    launch_localization_fusion = LaunchConfiguration("launch_localization_fusion")
    lidar_mount_mode = LaunchConfiguration("lidar_mount_mode")
    gimbal_use_base_footprint_odom = LaunchConfiguration("gimbal_use_base_footprint_odom")
    launch_fake_vel_transform = LaunchConfiguration("launch_fake_vel_transform")
    launch_chassis_vel_transform = LaunchConfiguration("launch_chassis_vel_transform")
    mpc_cmd_vel_topic = LaunchConfiguration("mpc_cmd_vel_topic")
    fake_vel_output_topic = LaunchConfiguration("fake_vel_output_topic")
    chassis_vel_input_topic = LaunchConfiguration("chassis_vel_input_topic")
    chassis_vel_output_topic = LaunchConfiguration("chassis_vel_output_topic")
    launch_cmd_vel_arbiter = LaunchConfiguration("launch_cmd_vel_arbiter")
    require_serial_link = LaunchConfiguration("require_serial_link")
    require_gimbal_status = LaunchConfiguration("require_gimbal_status")
    log_level = LaunchConfiguration("log_level")
    slam = LaunchConfiguration("slam")

    declarations = [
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
        DeclareLaunchArgument("assets_dir", description="Root-owned maps, PCDs, parameters and RViz assets"),
        DeclareLaunchArgument("world", default_value=defaults["world"]),
        DeclareLaunchArgument(
            "map",
            default_value=[
                assets_dir,
                TextSubstitution(text="/map/"),
                world,
                TextSubstitution(text=".yaml"),
            ],
        ),
        DeclareLaunchArgument(
            "prior_pcd_file",
            default_value=[
                assets_dir,
                TextSubstitution(text="/pcd/"),
                world,
                TextSubstitution(text=".pcd"),
            ],
        ),
        DeclareLaunchArgument("use_sim_time", default_value=defaults["use_sim_time"]),
        DeclareLaunchArgument(
            "params_file",
            default_value=[assets_dir, TextSubstitution(text="/params/node_params.yaml")],
        ),
        DeclareLaunchArgument("use_respawn", default_value=defaults["use_respawn"]),
        DeclareLaunchArgument("use_robot_state_pub", default_value=defaults["use_robot_state_pub"]),
        DeclareLaunchArgument("use_rviz", default_value=defaults["use_rviz"]),
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value=[assets_dir, TextSubstitution(text="/rviz/sentry_default_view.rviz")],
        ),
        DeclareLaunchArgument("rviz_force_software", default_value=defaults["rviz_force_software"]),
        DeclareLaunchArgument("launch_joy_teleop", default_value=defaults["launch_joy_teleop"]),
        DeclareLaunchArgument("launch_small_gicp_relocalization", default_value=defaults["launch_small_gicp_relocalization"]),
        DeclareLaunchArgument("launch_localization_fusion", default_value=defaults["launch_localization_fusion"]),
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
        DeclareLaunchArgument("chassis_vel_output_topic", default_value=defaults["chassis_vel_output_topic"]),
        DeclareLaunchArgument("launch_cmd_vel_arbiter", default_value=defaults["launch_cmd_vel_arbiter"]),
        DeclareLaunchArgument(
            "require_serial_link",
            default_value=IfElseSubstitution(use_robot_state_pub, "False", "True"),
        ),
        DeclareLaunchArgument("require_gimbal_status", default_value=defaults["require_gimbal_status"]),
        DeclareLaunchArgument("log_level", default_value=defaults["log_level"]),
        DeclareLaunchArgument("slam", default_value=defaults["slam"]),
    ]
    prior_preflight = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "prior_pcd_preflight.launch.py")),
        launch_arguments={
            "world": world, "prior_pcd_file": prior_pcd_file,
            "launch_small_gicp_relocalization": launch_small_gicp_relocalization,
        }.items(),
    )
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "robot_state_publisher_launch.py")),
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={"namespace": namespace, "use_sim_time": use_sim_time}.items(),
    )
    livox = Node(
        package="livox_ros_driver2", executable="livox_ros_driver2_node", name="livox_ros_driver2",
        namespace=namespace, output="screen", parameters=[params_file, {"use_sim_time": use_sim_time}],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace, "chassis_type": chassis_type,
            "chassis_params_file": chassis_params_file, "map": map_yaml_file, "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time, "params_file": params_file, "use_respawn": use_respawn,
            "use_robot_state_pub": use_robot_state_pub,
            "launch_small_gicp_relocalization": launch_small_gicp_relocalization,
            "launch_localization_fusion": launch_localization_fusion,
            "lidar_mount_mode": lidar_mount_mode,
            "gimbal_use_base_footprint_odom": gimbal_use_base_footprint_odom,
            "launch_fake_vel_transform": launch_fake_vel_transform,
            "launch_chassis_vel_transform": launch_chassis_vel_transform,
            "mpc_cmd_vel_topic": mpc_cmd_vel_topic,
            "fake_vel_output_topic": fake_vel_output_topic,
            "chassis_vel_input_topic": chassis_vel_input_topic,
            "chassis_vel_output_topic": chassis_vel_output_topic,
            "launch_cmd_vel_arbiter": launch_cmd_vel_arbiter,
            "require_serial_link": require_serial_link,
            "require_gimbal_status": require_gimbal_status, "log_level": log_level,
            "slam": slam,
            "use_identified_odometry": use_identified_odometry,
        }.items(),
    )
    joy = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        condition=IfCondition(launch_joy_teleop),
        launch_arguments={
            "namespace": namespace, "use_sim_time": use_sim_time, "joy_config_file": params_file,
        }.items(),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace, "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file, "rviz_force_software": rviz_force_software,
        }.items(),
    )

    def _apply_resolved_chassis(context):
        chassis, cp_file = _resolve_chassis_from_params(
            params_file.perform(context),
            chassis_type.perform(context),
            chassis_params_file.perform(context),
            assets_dir.perform(context),
        )
        return [
            SetLaunchConfiguration("chassis_type", chassis),
            SetLaunchConfiguration("chassis_params_file", cp_file),
        ]

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("LD_LIBRARY_PATH", _filtered_ld_library_path()))
    for declaration in declarations:
        ld.add_action(declaration)
    ld.add_action(OpaqueFunction(function=_apply_resolved_chassis))
    ld.add_action(prior_preflight)
    for action in (robot_state_publisher, livox, navigation, joy, rviz):
        ld.add_action(action)
    return ld
