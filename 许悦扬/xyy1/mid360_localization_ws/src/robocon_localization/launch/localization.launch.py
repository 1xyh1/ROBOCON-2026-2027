"""Start and supervise live MID-360 localization."""

import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from robocon_core.runtime_assets import standalone_localization_arguments


def start_localization(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    config_dir = Path(get_package_share_directory("robocon_localization")) / "config"
    state = Path(value("state_dir")).expanduser().resolve()
    lio = Path(value("lio_config")).expanduser().resolve() if value("lio_config") else None
    livox = Path(value("livox_config")).expanduser().resolve() if value("livox_config") else None
    if value("map_dir"):
        map_dir = Path(value("map_dir")).expanduser().resolve()
        arguments = standalone_localization_arguments(
            map_dir, config_dir, state, lio_config=lio, livox_config=livox,
        )
        pipeline_arguments = {
            name: arguments[name]
            for name in ("lio_config_file", "livox_config", "mid360_ip", "mid360_host_ip",
                         "localization_config")
        }
        description = f"FAST-LIO2 fixed map {map_dir}"
    else:
        livox = livox or config_dir / "livox_mid360_mini_host.json"
        network = json.loads(livox.read_bytes())
        pipeline_arguments = {
            "lio_config_file": str(lio or config_dir / "fast_lio.yaml"),
            "livox_config": str(livox),
            "mid360_ip": network["lidar_configs"][0]["ip"],
            "mid360_host_ip": network["MID360"]["host_net_info"]["cmd_data_ip"],
        }
        if value("pose_filter_config"):
            pipeline_arguments["pose_filter_config"] = str(Path(value("pose_filter_config")).expanduser().resolve())
        description = "FAST-LIO2 relative to the first valid MID-360 pose"
    pipeline_arguments.update(state_dir=str(state), ptp_utc_offset_s=str(int(value("ptp_utc_offset_s"))))
    command = [
        sys.executable, "-m", "robocon_localization.localization_session",
        "ros2", "launch", "robocon_localization", "mid360_pipeline.launch.py",
        *(f"{name}:={setting}" for name, setting in pipeline_arguments.items()),
    ]
    return [
        LogInfo(msg=description),
        ExecuteProcess(
            cmd=command, name="localization_session", output="screen", sigterm_timeout="14",
            on_exit=[Shutdown(reason="Localization session stopped")],
        ),
    ]


def generate_launch_description():
    default_state = Path.home() / ".local/state/mid360-localization"
    return LaunchDescription([
        DeclareLaunchArgument("map_dir", default_value="",
                              description="Optional saved map bundle; empty uses the startup pose"),
        DeclareLaunchArgument("lio_config", default_value="", description="Optional FAST-LIO2 YAML override"),
        DeclareLaunchArgument("livox_config", default_value="", description="Optional Livox network JSON override"),
        DeclareLaunchArgument("pose_filter_config", default_value="",
                              description="Optional YAML for the no-map pose filter"),
        DeclareLaunchArgument("state_dir", default_value=str(default_state)),
        DeclareLaunchArgument("ptp_utc_offset_s", default_value="37"),
        OpaqueFunction(function=start_localization),
    ])
