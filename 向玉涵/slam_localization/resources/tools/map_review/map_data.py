"""Read the map bundle exported by robocon_global_localization."""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


@dataclass
class SavedMap:
    directory: Path
    pcd: Path
    point_count: int | None
    times: np.ndarray
    positions: np.ndarray
    rotations: np.ndarray
    lio_positions: np.ndarray
    loop_pairs: list[tuple[int, int]]
    loop_attempts: int | None


def load_map(directory: Path) -> SavedMap:
    directory = directory.resolve()
    metadata = yaml.safe_load((directory / "map.yaml").read_text(encoding="utf-8"))
    if (metadata["frame"], metadata["up_axis"]) != ("map", "z"):
        raise ValueError(f"{directory}: expected frame=map and up_axis=z")
    with (directory / "poses.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    keys = ("stamp", "x", "y", "z", "qx", "qy", "qz", "qw", "local_x", "local_y", "local_z")
    data = np.array([[float(row[key]) for key in keys] for row in rows])
    if not rows or len(rows) != metadata["keyframes"] or any(
        int(row["index"]) != i for i, row in enumerate(rows)
    ):
        raise ValueError(f"{directory}: missing or inconsistent keyframes")
    if not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f"{directory}: invalid pose values or keyframe timestamps")
    norms = np.linalg.norm(data[:, 4:8], axis=1)
    if np.any(np.abs(norms - 1) > 0.02):
        raise ValueError(f"{directory}: invalid keyframe quaternion")
    # The first map exporter wrote no loop_pairs field for maps with zero loops.
    pairs = [(target, source) for target, source in metadata.get("loop_pairs", [])]
    if len(pairs) != metadata["loops"] or any(
        not 0 <= target < source < len(rows) for target, source in pairs
    ):
        raise ValueError(f"{directory}: inconsistent loop pairs")
    return SavedMap(
        directory, directory / metadata["pcd_file"], metadata.get("map_points"), data[:, 0],
        data[:, 1:4], data[:, 4:8] / norms[:, None], data[:, 8:11], pairs, metadata.get("loop_attempts"),
    )


def load_xyz(saved: SavedMap) -> np.ndarray:
    with saved.pcd.open("rb") as stream:
        header = {}
        for raw in stream:
            line = raw.decode("ascii").split()
            if line and not line[0].startswith("#"):
                header[line[0]] = line[1:]
                if line[0] == "DATA":
                    break
        fields = header["FIELDS"]
        if (fields != ["x", "y", "z", "intensity"] or header["DATA"] != ["binary"]
                or header["TYPE"] != ["F"] * 4 or header["SIZE"] != ["4"] * 4
                or header["COUNT"] != ["1"] * 4):
            raise ValueError(f"{saved.pcd}: expected the mapper's binary XYZI PCD")
        payload = stream.read()
    count = int(header["POINTS"][0])
    if (count < 1 or len(payload) != count * 16
            or (saved.point_count is not None and count != saved.point_count)):
        raise ValueError(f"{saved.pcd}: point count and payload disagree")
    points = np.ascontiguousarray(np.frombuffer(payload, dtype="<f4").reshape(-1, 4)[:, :3])
    if not np.isfinite(points).all():
        raise ValueError(f"{saved.pcd}: non-finite XYZ coordinates")
    return points
