"""Start live loop mapping with optional raw sensor recording."""

from datetime import datetime
from ipaddress import IPv4Address
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import LogInfo, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from robocon_core.slam_profile import CAMERA_TOPICS, LIDAR_TOPICS, fusion_config_dir, snapshot_fusion_config
import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = PROJECT_ROOT / "config"
LIDAR_TOPIC = "/livox/lidar"
IMU_TOPIC = "/livox/imu"


def read_fast_lio_config(lio_config):
    lio_yaml = lio_config.read_bytes()
    parameters = yaml.safe_load(lio_yaml)["/**"]["ros__parameters"]
    # The mapper pairs these frames and uses the fixed LiDAR-to-IMU offset for its rays.
    required = {
        "common": {
            "lid_topic": LIDAR_TOPIC, "imu_topic": IMU_TOPIC,
            "odom_frame": "odom", "body_frame": "mid360_imu", "publish_tf": True,
        },
        "preprocess": {"lidar_type": 1},
        "mapping": {"extrinsic_est_en": False},
        "publish": {"scan_publish_en": True, "scan_bodyframe_pub_en": True},
    }
    for section, values in required.items():
        for key, value in values.items():
            configured = parameters[section].get(key)
            if type(configured) is not type(value) or configured != value:
                raise ValueError(f"{lio_config} requires {section}.{key} = {value!r} for mapping")
    if parameters.get("pcd_save", {}).get("pcd_save_en", False):
        raise ValueError(f"{lio_config} requires pcd_save.pcd_save_en = false for map directory output")
    return lio_yaml


def start_mapping(context):
    fusion = fusion_config_dir(CONFIG_DIR)
    livox_config = CONFIG_DIR / LaunchConfiguration("livox_config").perform(context)
    livox_json = livox_config.read_bytes()
    if fusion is None:
        lio_yaml = read_fast_lio_config(CONFIG_DIR / LaunchConfiguration("config").perform(context))
    livox = json.loads(livox_json)
    devices = livox["lidar_configs"]
    if len(devices) != 1:
        raise ValueError(f"{livox_config} must describe one MID-360")
    lidar_ip = str(IPv4Address(devices[0]["ip"]))
    host_ip = str(IPv4Address(livox["MID360"]["host_net_info"]["cmd_data_ip"]))

    map_name = LaunchConfiguration("map_name").perform(context) or datetime.now().strftime("%Y%m%d_%H%M%S")
    if map_name in (".", "..") or "/" in map_name or "\\" in map_name:
        raise ValueError("map_name must be a single directory name")
    map_dir = PROJECT_ROOT / LaunchConfiguration("map_dir").perform(context)
    output = (map_dir / map_name).resolve()
    bringup = Path(get_package_share_directory("robocon_bringup")) / "launch/upper_computer.launch.py"

    record = LaunchConfiguration("record").perform(context) == "true"
    if record:
        bag_path = PROJECT_ROOT / "bag" / map_name
        if bag_path.exists():
            raise FileExistsError(bag_path)
    if fusion is not None:
        camera_config = CONFIG_DIR / LaunchConfiguration("camera_config").perform(context)
        camera_yaml = camera_config.read_bytes()
        camera_settings = yaml.safe_load(camera_yaml)
        if camera_settings.get("enable_color") is not True:
            raise ValueError(f"{camera_config} requires enable_color = true for FAST-LIVO2")

    output.mkdir(parents=True, exist_ok=False)
    livox_snapshot = output / "livox.json"
    livox_snapshot.write_bytes(livox_json)
    if fusion is None:
        lio_snapshot = output / "fast_lio.yaml"
        lio_snapshot.write_bytes(lio_yaml)
        frontend_args = {"lio_config_file": str(lio_snapshot)}
        frontend = "FAST-LIO2"
    else:
        snapshot = snapshot_fusion_config(fusion, output)
        camera_snapshot = output / "d435i.yaml"
        camera_snapshot.write_bytes(camera_yaml)
        frontend_args = {
            "fast_livo2_config_dir": str(snapshot), "slam_camera_config": str(camera_snapshot),
        }
        frontend = "FAST-LIVO2"

    actions = [LogInfo(msg=f"{frontend} mapping output {output}")]
    if record:
        bag_path.parent.mkdir(parents=True, exist_ok=True)
        (output / "bag").symlink_to(bag_path, target_is_directory=True)
        topics = (*LIDAR_TOPICS, *(CAMERA_TOPICS if fusion is not None else ()), "/tf", "/tf_static")
        actions.append(ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", "sqlite3", "-o", str(bag_path), *topics],
            name="mapping_bag_recorder",
            output="screen",
            sigterm_timeout="30",
            on_exit=[Shutdown(reason="Mapping bag recorder exited")],
        ))

    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(bringup)),
        launch_arguments={
            "with_mid360": "true",
            "with_lio": "true",
            "with_camera": "false",
            "with_rviz": LaunchConfiguration("rviz").perform(context),
            "use_sim_time": "false",
            "mapping_output": str(output),
            "localization_config": "",
            "livox_config": str(livox_snapshot),
            "mid360_ip": lidar_ip,
            "mid360_host_ip": host_ip,
            **frontend_args,
        }.items(),
    ))
    return actions


def generate_launch_description():
    # Launch arguments are strings. Keep timestamped map names exactly as written.
    with (CONFIG_DIR / "mapping_launch.yaml").open(encoding="utf-8") as stream:
        defaults = yaml.load(stream, Loader=yaml.BaseLoader)
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=defaults["config"],
                              description="FAST-LIO YAML in config/ or an absolute path"),
        DeclareLaunchArgument("livox_config", default_value=defaults["livox_config"],
                              description="MID-360 JSON in config/ or an absolute path"),
        DeclareLaunchArgument("camera_config", default_value=defaults["camera_config"],
                              description="D435i YAML in config/ or an absolute path for FAST-LIVO2"),
        DeclareLaunchArgument("map_dir", default_value=defaults["map_dir"],
                              description="Map root relative to the project, or an absolute path"),
        DeclareLaunchArgument("map_name", default_value=defaults["map_name"],
                              description="New map directory name; defaults to a timestamp"),
        DeclareLaunchArgument("record", default_value=defaults["record"].lower(), choices=["true", "false"],
                              description="Record the selected frontend's raw inputs and TF under bag/"),
        DeclareLaunchArgument("rviz", default_value=defaults["rviz"].lower(), choices=["true", "false"],
                              description="Open the mapping view in RViz"),
        OpaqueFunction(function=start_mapping),
    ])
