"""Compute an offline mechanical initial guess; never publish TF or approve calibration.

Dimensions are signed coordinates in B: camera-forward, camera-left, up.
See docs/sensor-rig-extrinsics-2026-10-05.md before using this photo-specific model.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
DRAFT = ROOT / "config/design/mid360_d435i_rig_nominal.yaml"


def transform(rotation, translation) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def derive(draft: dict, factory: dict, front_glass_x_mm: float,
           ir_center_height_mm: float, camera_mount_y_mm: float) -> dict:
    if factory["serial"] != draft["camera_serial"]:
        raise ValueError("factory evidence serial differs from the rig camera")
    dimensions = np.array([front_glass_x_mm, ir_center_height_mm, camera_mount_y_mm])
    if not np.isfinite(dimensions).all():
        raise ValueError("mount coordinates must be finite")
    manual = draft["manual_nominals_mm"]
    rotations = draft["nominal_rotations"]
    T_B_L = transform(rotations["B_from_L"],
                      [0, 0, manual["mid360_origin_above_bottom_plane"] / 1000])
    T_B_D = transform(rotations["B_from_D"], [
        (front_glass_x_mm - manual["depth_origin_behind_front_glass"]) / 1000,
        (camera_mount_y_mm + manual[
            "depth_left_IR_offset_to_tripod_axis_toward_camera_left"]) / 1000,
        ir_center_height_mm / 1000,
    ])
    T_D_L = np.linalg.inv(T_B_D) @ T_B_L
    factory_ex = factory["depth_to_color"]
    T_C_D = transform(factory_ex["rotation_row_major"], factory_ex["translation_m"])
    T_C_L = T_C_D @ T_D_L
    # camera_link has the depth origin, but ROS body axes, not optical axes.
    T_B_camera_link = transform(np.eye(3), T_B_D[:3, 3])
    T_L_camera_link = np.linalg.inv(T_B_L) @ T_B_camera_link
    return {
        "status": "mechanical_initialization_only", "approved": False,
        "publish_tf": False, "camera_serial": factory["serial"],
        "rotation_source": "photo_and_manual_nominal_not_measured",
        "transform_convention": "p_target = T_target_source @ [p_source, 1]",
        "translation_unit": "m", "matrix_storage": "row_major",
        "input_coordinates_mm": {
            "front_glass_x_mm": front_glass_x_mm,
            "ir_center_height_mm": ir_center_height_mm,
            "camera_mount_y_mm": camera_mount_y_mm,
        },
        "T_D_L": T_D_L.tolist(),
        "T_L_D": np.linalg.inv(T_D_L).tolist(),
        "T_C_L": T_C_L.tolist(),
        "T_L_C": np.linalg.inv(T_C_L).tolist(),
        "T_L_camera_link": T_L_camera_link.tolist(),
        "T_camera_link_L": np.linalg.inv(T_L_camera_link).tolist(),
        "unverified": ["installation_angles", "actual_imager_mount_offsets",
                       "LIDAR_camera_projection", "residual_time_offset",
                       "rig_to_base_link", "FAST_LIO_LIDAR_IMU_extrinsics"],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--draft", type=Path, default=DRAFT)
    parser.add_argument("--factory", type=Path)
    parser.add_argument("--front-glass-x-mm", type=float, required=True)
    parser.add_argument("--ir-center-height-mm", type=float, required=True)
    parser.add_argument("--camera-mount-y-mm", type=float, required=True,
                        help="Use 0 only if accepting nominal lateral hole centering")
    args = parser.parse_args()
    draft = yaml.safe_load(args.draft.read_text(encoding="utf-8"))
    factory_path = args.factory or ROOT / draft["factory_evidence"]
    factory = json.loads(factory_path.read_text(encoding="utf-8"))
    report = derive(draft, factory, args.front_glass_x_mm,
                    args.ir_center_height_mm, args.camera_mount_y_mm)
    report["sources"] = {
        "draft_sha256": hashlib.sha256(args.draft.read_bytes()).hexdigest(),
        "factory_sha256": hashlib.sha256(factory_path.read_bytes()).hexdigest(),
    }
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
