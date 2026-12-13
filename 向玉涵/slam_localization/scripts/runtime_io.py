"""Shared, read-only checks for the profile-driven no-motion runtime tools."""

from __future__ import annotations

import json
import os
from pathlib import Path
import signal
from typing import Mapping


DEFAULT_ROS_DOMAIN_ID = "0"


def linux_process_identity(pid: int, proc_root: Path = Path("/proc")) -> dict | None:
    """Keep the Linux start tick alongside a PID to avoid signaling a reused PID."""
    try:
        fields = (proc_root / str(pid) / "stat").read_text().rsplit(")", 1)[1].split()
        return {"pid": pid, "start_ticks": int(fields[19])}
    except (OSError, IndexError, ValueError):
        return None


def signal_identified_group(identity: dict | None, sig: signal.Signals) -> bool:
    if not identity or linux_process_identity(identity["pid"]) != identity:
        return False
    try:
        os.killpg(identity["pid"], sig)
        return True
    except ProcessLookupError:
        return False


def ros_domain_id(environment: Mapping[str, str] | None = None) -> str:
    """Keep the launcher and recorder on the same ROS graph by default."""
    source = os.environ if environment is None else environment
    raw = source.get("ROS_DOMAIN_ID", DEFAULT_ROS_DOMAIN_ID)
    if not raw.isdecimal() or not 0 <= int(raw) <= 232:
        raise ValueError("ROS_DOMAIN_ID must be an integer from 0 through 232")
    return str(int(raw))


def state_directory(explicit: Path | None, environment: Mapping[str, str] | None = None) -> Path:
    source = os.environ if environment is None else environment
    configured = source.get("ROBOCON_STATE_DIR", "").strip()
    return (explicit or (Path(configured) if configured else
            Path.home() / ".local/state/robocon2027")).expanduser().resolve()


def validate_livox_config(profile, path: Path) -> None:
    """Reject stale driver network JSON before starting or recording sensors."""
    data = json.loads(path.read_text(encoding="utf-8"))
    host = data["MID360"]["host_net_info"]
    host_fields = ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip")
    for field in host_fields:
        if host.get(field) != profile.mid360_host_ip:
            raise ValueError(f"Livox {field} differs from runtime profile host_ip")
    devices = data["lidar_configs"]
    if not isinstance(devices, list) or len(devices) != 1 or devices[0].get("ip") != profile.mid360_ip:
        raise ValueError("Livox lidar_configs IP differs from runtime profile mid360.ip")
