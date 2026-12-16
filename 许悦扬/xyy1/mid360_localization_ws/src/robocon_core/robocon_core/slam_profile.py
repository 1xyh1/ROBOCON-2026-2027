"""Shared frontend selection and raw SLAM recording inputs."""

from pathlib import Path

import yaml


LIDAR_TOPICS = ("/livox/lidar", "/livox/imu", "/livox/clock_device", "/livox/clock_packets")
COLOR_TOPICS = (
    "/camera/camera/color/image_raw",
    "/camera/camera/color/camera_info",
    "/camera/camera/color/metadata",
)
CAMERA_TOPICS = (
    *COLOR_TOPICS,
    "/camera/camera/aligned_depth_to_color/image_raw",
    "/camera/camera/depth/metadata",
)
FUSION_PROFILE = "fast_livo2"
FUSION_FILES = ("livo.yaml", "camera.json")


def fusion_config_dir(config_dir: Path, map_dir: Path | None = None) -> Path | None:
    path = config_dir / "slam.yaml"
    enabled = yaml.safe_load(path.read_text(encoding="utf-8"))["use_fast_livo2"]
    if type(enabled) is not bool:
        raise ValueError(f"{path}: use_fast_livo2 must be a YAML boolean")
    if not enabled:
        return None
    if map_dir is not None:
        snapshot = map_dir / FUSION_PROFILE
        if snapshot.is_dir():
            return snapshot
    return config_dir / FUSION_PROFILE


def snapshot_fusion_config(source: Path, map_dir: Path) -> Path:
    assets = [(name, (source / name).read_bytes()) for name in FUSION_FILES]
    snapshot = map_dir / FUSION_PROFILE
    snapshot.mkdir()
    for name, data in assets:
        (snapshot / name).write_bytes(data)
    return snapshot


def camera_driver_config(config_dir: Path, map_dir: Path) -> Path:
    snapshot = map_dir / "d435i.yaml"
    if (map_dir / FUSION_PROFILE).is_dir() and snapshot.is_file():
        return snapshot
    profile = yaml.safe_load((config_dir / "mapping_launch.yaml").read_text(encoding="utf-8"))
    return config_dir / profile["camera_config"]
