"""Run one localization session with a shared odometry epoch."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from robocon_localization.odom_session import allocate_odom_epoch
import yaml


def start_pipeline(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    global_config = value("localization_config")
    frontend = Path(get_package_prefix("fast_lio")) / "lib/fast_lio/fastlio_mapping"
    epoch = allocate_odom_epoch(Path(value("state_dir")) / "odom_epoch.json")
    offset = int(value("ptp_utc_offset_s"))
    lio_parameters = []
    filter_config = value("pose_filter_config")
    if filter_config and not global_config:
        if not Path(filter_config).is_file():
            raise FileNotFoundError(filter_config)
        lio_parameters.append(filter_config)
    lio_parameters.append({
        "frontend_executable": str(frontend), "config_file": value("lio_config_file"),
        "odom_epoch": epoch, "use_sim_time": False, "publish_relative_pose": not global_config,
    })

    nodes = [
        Node(
            package="livox_ros_driver2", executable="livox_ros_driver2_node",
            name="livox_lidar_publisher", output="screen",
            additional_env={"ROBOCON_LIVOX_PTP_TAI_UTC_OFFSET_S": str(offset),
                            "ROBOCON_LIVOX_REQUIRE_PTP": "1"},
            parameters=[{
                "xfer_format": 1, "multi_topic": 0, "data_src": 0, "publish_freq": 10.0,
                "output_data_type": 0, "frame_id": "mid360_link",
                "user_config_path": value("livox_config"),
            }],
            on_exit=[Shutdown(reason="MID-360 driver exited")],
        ),
        Node(
            package="robocon_time_alignment", executable="mid360_stamp_monitor_node", output="screen",
            parameters=[{"ptp_utc_offset_s": offset}],
            on_exit=[Shutdown(reason="MID-360 time monitor exited")],
        ),
        Node(
            package="robocon_time_alignment", executable="mid360_clock_query_node", output="screen",
            parameters=[{"lidar_ip": value("mid360_ip"), "host_ip": value("mid360_host_ip")}],
            on_exit=[Shutdown(reason="MID-360 clock query exited")],
        ),
        Node(
            package="robocon_localization", executable="lio_session_supervisor", output="screen",
            parameters=lio_parameters,
            on_exit=[Shutdown(reason="FAST-LIO2 session exited")],
        ),
    ]
    if not global_config:
        return nodes

    global_parameters = yaml.safe_load(Path(global_config).read_text(encoding="utf-8"))[
        "global_localizer"
    ]["ros__parameters"]
    anchor_parameters = {key: global_parameters[key] for key in ("map_id", "calibration_id", "floor")}
    if "maximum_scan_age_s" in global_parameters:
        anchor_parameters["maximum_scan_age_s"] = global_parameters["maximum_scan_age_s"]
    return nodes + [
        Node(
            package="robocon_global_localization", executable="global_localizer_node",
            name="global_localizer", output="screen",
            parameters=[global_parameters, {"odom_epoch": epoch, "publish_tf": True,
                                            "continuous_enabled": True}],
            on_exit=[Shutdown(reason="Global localizer exited")],
        ),
        Node(
            package="robocon_localization", executable="auto_relocalize_node", output="screen",
            parameters=[anchor_parameters, {"odom_epoch": epoch}],
            on_exit=[Shutdown(reason="Automatic relocalization exited")],
        ),
    ]


def generate_launch_description():
    arguments = ("state_dir", "ptp_utc_offset_s", "livox_config", "mid360_ip",
                 "mid360_host_ip", "lio_config_file")
    return LaunchDescription([
        *(DeclareLaunchArgument(name) for name in arguments),
        DeclareLaunchArgument("localization_config", default_value=""),
        DeclareLaunchArgument("pose_filter_config", default_value=""),
        OpaqueFunction(function=start_pipeline),
    ])
