import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration, PythonExpression


def _load_nav_defaults(pkg_dir):
    cfg_path = os.path.join(pkg_dir, "config", "launch_defaults.yaml")
    with open(cfg_path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}
    merged = {}
    for section in ("common", "localization", "auto_mapping"):
        for k, v in (raw.get(section) or {}).items():
            merged[str(k)] = str(v)
    return merged


def generate_launch_description():
    bringup_dir = get_package_share_directory("ats_nav_bringup")
    defaults = _load_nav_defaults(bringup_dir)
    launch_dir = os.path.join(bringup_dir, "launch")
    namespace = LaunchConfiguration("namespace")
    chassis_type = LaunchConfiguration("chassis_type")
    chassis_params_file = LaunchConfiguration("chassis_params_file")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_identified_odometry = LaunchConfiguration("use_identified_odometry")
    params_file = LaunchConfiguration("params_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_respawn = LaunchConfiguration("use_respawn")
    launch_small_gicp_relocalization = LaunchConfiguration("launch_small_gicp_relocalization")
    launch_localization_fusion = LaunchConfiguration("launch_localization_fusion")
    lidar_mount_mode = LaunchConfiguration("lidar_mount_mode")
    gimbal_use_base_footprint_odom = LaunchConfiguration("gimbal_use_base_footprint_odom")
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
    slam = LaunchConfiguration("slam")

    declarations = [
        DeclareLaunchArgument("use_identified_odometry", default_value=defaults["use_identified_odometry"]),
        DeclareLaunchArgument("namespace", default_value=defaults["namespace"]),
        DeclareLaunchArgument("chassis_type", default_value=defaults["chassis_type"]),
        DeclareLaunchArgument("chassis_params_file", default_value=""),
        DeclareLaunchArgument("map", description="Static map YAML path"),
        DeclareLaunchArgument("prior_pcd_file", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value=defaults["use_sim_time"]),
        DeclareLaunchArgument("params_file", description="Root-owned node parameter YAML path"),
        DeclareLaunchArgument("use_robot_state_pub", default_value=defaults["use_robot_state_pub"]),
        DeclareLaunchArgument("use_respawn", default_value=defaults["use_respawn"]),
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
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "localization_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "chassis_type": chassis_type,
            "map": map_yaml_file,
            "use_sim_time": use_sim_time,
            "prior_pcd_file": prior_pcd_file,
            "params_file": params_file,
            "use_respawn": use_respawn,
            "launch_small_gicp_relocalization": launch_small_gicp_relocalization,
            "slam": slam,
            "use_identified_odometry": use_identified_odometry,
            "launch_localization_fusion": launch_localization_fusion,
            "lidar_mount_mode": lidar_mount_mode,
            "gimbal_use_base_footprint_odom": gimbal_use_base_footprint_odom,
            "log_level": log_level,
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "navigation_launch.py")),
        launch_arguments={
            "mapping_mode": slam,
            "use_identified_odometry": use_identified_odometry,
            "namespace": namespace,
            "chassis_type": chassis_type,
            "chassis_params_file": chassis_params_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "use_robot_state_pub": use_robot_state_pub,
            "use_respawn": use_respawn,
            "lidar_mount_mode": lidar_mount_mode,
            "gimbal_use_base_footprint_odom": gimbal_use_base_footprint_odom,
            "launch_fake_vel_transform": launch_fake_vel_transform,
            "launch_chassis_vel_transform": launch_chassis_vel_transform,
            "fake_vel_output_topic": fake_vel_output_topic,
            "chassis_vel_input_topic": chassis_vel_input_topic,
            "mpc_cmd_vel_topic": mpc_cmd_vel_topic,
            "chassis_vel_output_topic": chassis_vel_output_topic,
            "launch_cmd_vel_arbiter": launch_cmd_vel_arbiter,
            "require_serial_link": require_serial_link,
            "require_gimbal_status": require_gimbal_status,
            "log_level": log_level,
        }.items(),
    )

    ld = LaunchDescription()
    ld.add_action(SetEnvironmentVariable("RCUTILS_LOGGING_BUFFERED_STREAM", "1"))
    ld.add_action(SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1"))
    for declaration in declarations:
        ld.add_action(declaration)
    ld.add_action(localization)
    ld.add_action(navigation)
    return ld
