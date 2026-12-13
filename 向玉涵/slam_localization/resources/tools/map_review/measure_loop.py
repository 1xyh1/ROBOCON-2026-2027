"""Measure closure from a saved mapping run, its bag, or both."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np
import yaml

from map_data import SavedMap, load_map


def angle_deg(a, b):
    b = np.where(np.sum(a * b, axis=-1, keepdims=True) < 0, -b, b)
    return np.degrees(4 * np.arctan2(np.linalg.norm(a - b, axis=-1),
                                    np.linalg.norm(a + b, axis=-1)))


def inverse(q):
    return q * [-1, -1, -1, 1]


def multiply(a, b):
    v, w = a[:3], a[3]
    u, s = b[:3], b[3]
    return np.r_[w * u + s * v + np.cross(v, u), w * s - v @ u]


def rotate(q, points):
    cross = 2 * np.cross(q[:3], points)
    return points + q[3] * cross + np.cross(q[:3], cross)


def gap(start, end, start_q=None, end_q=None):
    delta = end - start
    return {
        "delta_xyz_m": delta.tolist(),
        "xy_m": float(np.linalg.norm(delta[:2])),
        "xyz_m": float(np.linalg.norm(delta)),
        "rotation_deg": float(angle_deg(start_q, end_q)) if start_q is not None else None,
    }


def map_result(saved: SavedMap):
    result = {
        "directory": str(saved.directory),
        "keyframes": len(saved.times),
        "accepted_loop_pairs_target_source": saved.loop_pairs,
        "loop_attempts": saved.loop_attempts,
        "sample": "first_and_last_saved_keyframe",
        "stamp_s": saved.times[[0, -1]].tolist(),
    }
    if len(saved.times) >= 2:
        result["fast_lio"] = gap(saved.lio_positions[0], saved.lio_positions[-1])
        result["optimized"] = gap(saved.positions[0], saved.positions[-1],
                                  saved.rotations[0], saved.rotations[-1])
    return result


def bag_transforms(directory):
    if sys.platform == "win32":
        from rosbags.rosbag2 import Reader
        from rosbags.typesys import Stores, get_typestore

        types = get_typestore(Stores.ROS2_HUMBLE)
        with Reader(directory) as reader:
            topics = [c for c in reader.connections if c.topic == "/tf"
                      and c.msgtype == "tf2_msgs/msg/TFMessage"]
            if not topics:
                raise ValueError(f"{directory}: /tf was not recorded")
            for connection, _, payload in reader.messages(connections=topics):
                yield from types.deserialize_cdr(payload, connection.msgtype).transforms
        return

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    metadata = yaml.safe_load((directory / "metadata.yaml").read_text(encoding="utf-8"))
    storage_id = metadata["rosbag2_bagfile_information"]["storage_identifier"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(directory), storage_id=storage_id),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/tf"]))
    while reader.has_next():
        _, payload, _ = reader.read_next()
        yield from deserialize_message(payload, TFMessage).transforms


def read_track(transforms):
    times, positions, rotations = [], [], []
    for tf in transforms:
        if (tf.header.frame_id, tf.child_frame_id) != ("odom", "mid360_imu"):
            continue
        times.append(tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec)
        p, q = tf.transform.translation, tf.transform.rotation
        positions.append((p.x, p.y, p.z))
        rotations.append((q.x, q.y, q.z, q.w))
    times, positions, rotations = map(np.asarray, (times, positions, rotations))
    if len(times) < 2:
        raise ValueError("bag has fewer than two odom -> mid360_imu transforms")
    norms = np.linalg.norm(rotations, axis=1)
    if (np.any(np.diff(times) <= 0) or not np.isfinite(positions).all()
            or not np.isfinite(norms).all() or np.any(np.abs(norms - 1) > 0.02)):
        raise ValueError("recorded odom -> mid360_imu has invalid poses or non-increasing stamps")
    return times, positions, rotations / norms[:, None]


def endpoint(times, positions, rotations, at_start):
    edge = 0 if at_start else -1
    mask = np.abs(times - times[edge]) <= 2_000_000_000
    t, p, q = times[mask], positions[mask], rotations[mask]
    center = np.median(p, axis=0)
    mean = np.sum(np.where(q @ q[0] < 0, -1, 1)[:, None] * q, axis=0)
    mean /= np.linalg.norm(mean)
    duration = float((t[-1] - t[0]) * 1e-9)
    max_gap = float(np.max(np.diff(t), initial=0) * 1e-9)
    radius = float(np.max(np.linalg.norm(p - center, axis=1)))
    max_angle = float(np.max(angle_deg(q, mean)))
    stats = {
        "window_stamp_ns": [int(t[0]), int(t[-1])], "samples": len(t), "duration_s": duration,
        "max_sample_gap_s": max_gap, "position_radius_m": radius, "rotation_radius_deg": max_angle,
        "stable": len(t) >= 10 and duration >= 1.5 and max_gap <= 0.3
        and radius <= 0.02 and max_angle <= 1.5,
    }
    return stats, center, mean, (int(t[0]) + int(t[-1])) // 2


def match_keyframes(saved, times, positions, rotations):
    # poses.csv uses 16 significant decimal digits; allow 5 us for CSV rounding.
    key_ns = np.rint(saved.times * 1e9).astype(np.int64)
    right = np.clip(np.searchsorted(times, key_ns), 1, len(times) - 1)
    left = right - 1
    indices = np.where(np.abs(times[left] - key_ns) < np.abs(times[right] - key_ns), left, right)
    matched = np.abs(times[indices] - key_ns) <= 5000
    if not (matched[0] and matched[-1]):
        raise ValueError("bag doesn't cover both saved boundary keyframes; measure map and bag separately")
    # The first graph pose is fixed by the prior. Its rotation identifies gravity leveling.
    level = multiply(saved.rotations[0], inverse(rotations[indices[0]]))
    position_deltas = rotate(level, positions[indices[matched]] - positions[indices[0]])
    expected = saved.lio_positions[matched] - saved.lio_positions[0]
    max_difference = float(np.max(np.linalg.norm(position_deltas - expected, axis=1)))
    if max_difference > 0.005:
        raise ValueError(f"bag and map disagree on FAST-LIO keyframe positions by {max_difference:.4f} m")
    return indices, level, {
        "matched_keyframes": int(matched.sum()), "map_keyframes": len(key_ns),
        "max_stamp_difference_us": float(np.max(np.abs(times[indices[matched]] - key_ns[matched])) / 1000),
        "max_fast_lio_position_difference_m": max_difference,
    }


def bag_result(track, saved, same_pose):
    times, positions, rotations = track
    a, ap, aq, at = endpoint(times, positions, rotations, True)
    b, bp, bq, bt = endpoint(times, positions, rotations, False)
    stationary = a["stable"] and b["stable"] and a["window_stamp_ns"][1] < b["window_stamp_ns"][0]
    if not stationary:
        ap, bp = positions[[0, -1]]
        aq, bq = rotations[[0, -1]]
        at, bt = int(times[0]), int(times[-1])
    excursion = float(np.max(np.linalg.norm(positions - ap, axis=1)))
    angular_excursion = float(np.max(angle_deg(rotations, aq)))
    observed_motion = excursion > 0.05 or angular_excursion > 3.0
    result = {
        "tf": "odom -> mid360_imu", "samples": len(times),
        "tf_stamp_range_ns": [int(times[0]), int(times[-1])],
        "tf_coverage_s": float((times[-1] - times[0]) * 1e-9),
        "max_sample_gap_s": float(np.max(np.diff(times)) * 1e-9),
        "max_translation_from_start_m": excursion,
        "max_rotation_from_start_deg": angular_excursion,
        "sample": "stationary_endpoint_windows" if stationary else "first_and_last_recorded_tf",
        "physical_closure_reference": same_pose and stationary and observed_motion,
        "start_window": a, "end_window": b,
        "endpoint_stamp_ns": [at, bt],
    }
    if saved is None:
        result["position_axes"] = "odom"
        result["fast_lio"] = gap(ap, bp, aq, bq)
    else:
        indices, level, alignment = match_keyframes(saved, times, positions, rotations)
        result["map_bag_alignment"] = alignment
        result["position_axes"] = "gravity_aligned_map"
        result["fast_lio"] = gap(rotate(level, ap), rotate(level, bp), aq, bq)
        if len(saved.times) >= 2:
            values = []
            propagated = []
            for key, p, q, t in [(0, ap, aq, at), (-1, bp, bq, bt)]:
                index = indices[key]
                correction_q = multiply(saved.rotations[key], inverse(rotations[index]))
                values.append((saved.positions[key] + rotate(correction_q, p - positions[index]),
                               multiply(correction_q, q)))
                propagated.append({
                    "offset_from_keyframe_s": float((t - int(times[index])) * 1e-9),
                    "translation_propagated_m": float(np.linalg.norm(p - positions[index])),
                    "rotation_propagated_deg": float(angle_deg(rotations[index], q)),
                })
            (p0, q0), (p1, q1) = values
            result["optimized_at_bag_endpoints"] = gap(p0, p1, q0, q1)
            result["endpoint_propagation"] = propagated
    return result


def print_gap(label, values):
    angle = values["rotation_deg"]
    rotation = f"{angle:.3f}°" if angle is not None else "未导出"
    print(f"{label}: XY {values['xy_m'] * 100:.2f} cm · 3D {values['xyz_m'] * 100:.2f} cm"
          f" · ΔZ {values['delta_xyz_m'][2] * 100:+.2f} cm · 姿态差 {rotation}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, help="directory with map.yaml and poses.csv")
    parser.add_argument("--bag", type=Path, help="ROS 2 bag (Humble on Linux or rosbags on Windows)")
    parser.add_argument("--same-pose", action="store_true",
                        help="operator confirmed a return to the same location and attitude")
    parser.add_argument("--output", type=Path, help="write JSON report to a new file")
    args = parser.parse_args()
    if not (args.map or args.bag):
        parser.error("provide --map, --bag or both")
    saved = load_map(args.map) if args.map else None
    report = {"operator_confirmed_same_pose": args.same_pose}
    if saved is not None:
        report["map"] = map_result(saved)
    if args.bag:
        track = read_track(bag_transforms(args.bag))
        report["bag"] = {"directory": str(args.bag.resolve()), **bag_result(track, saved, args.same_pose)}

    if saved is not None:
        attempts = f"，尝试 {saved.loop_attempts} 次" if saved.loop_attempts is not None else ""
        print(f"地图：{len(saved.times)} 个关键帧，接受 {len(saved.loop_pairs)} 条回环{attempts}。")
        if len(saved.times) >= 2:
            print_gap("FAST-LIO 关键帧首尾差", report["map"]["fast_lio"])
            print_gap("图优化关键帧首尾差", report["map"]["optimized"])
        else:
            print("只有一个关键帧，无法测量关键帧首尾差。")
    if args.bag:
        result = report["bag"]
        label = ("停稳闭合误差" if result["physical_closure_reference"] else
                 "稳定段首尾差" if result["sample"] == "stationary_endpoint_windows" else "录包首尾差")
        print_gap(f"FAST-LIO {label}", result["fast_lio"])
        if "optimized_at_bag_endpoints" in result:
            print_gap(f"图优化（补到录包端点）{label}", result["optimized_at_bag_endpoints"])
    if args.output:
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
            stream.write("\n")


if __name__ == "__main__":
    main()
