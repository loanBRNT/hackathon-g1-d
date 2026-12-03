"""Configuration: the robot (config/robot.yaml) and a deployment profile (config/sim.yaml, config/real.yaml)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
CONFIG_DIR = PROJECT_ROOT / "config"
ROBOT_CONFIG = CONFIG_DIR / "robot.yaml"
TASK_CONFIG = CONFIG_DIR / "task.yaml"
PROFILES = {"sim": CONFIG_DIR / "sim.yaml", "real": CONFIG_DIR / "real.yaml"}


@dataclass(frozen=True)
class Motor:
    """One commandable slot of rt/lowcmd."""
    slot: int
    joint: str
    kp: float
    kd: float
    lower: float
    upper: float
    max_speed: float
    gripper: bool = False

    def clip(self, q: float) -> float:
        return min(max(q, self.lower), self.upper)


def load_robot_config(path: str | Path = ROBOT_CONFIG) -> dict[str, Any]:
    cfg = yaml.safe_load(Path(path).read_text())
    cfg["urdf"] = str((PROJECT_ROOT / cfg["urdf"]).resolve())
    return cfg


def load_task_config(path: str | Path = TASK_CONFIG) -> dict[str, Any]:
    return yaml.safe_load(Path(path).read_text())


def load_profile(name_or_path: str | Path) -> dict[str, Any]:
    """`sim`, `real` or the path of a profile yaml."""
    path = PROFILES.get(str(name_or_path), Path(name_or_path))
    profile = yaml.safe_load(Path(path).read_text())
    if profile.get("target") not in ("sim", "real"):
        raise ValueError(f"{path}: 'target' must be 'sim' or 'real'")
    return profile


def motors(robot_cfg: dict[str, Any]) -> dict[int, Motor]:
    out = {}
    for slot, m in sorted(robot_cfg["motors"].items()):
        lo, hi = m["limits"]
        out[int(slot)] = Motor(int(slot), m["joint"], float(m["kp"]), float(m["kd"]), float(lo), float(hi),
                               float(m["max_speed"]), bool(m.get("gripper", False)))
    return out


def default_gains(robot_cfg: dict[str, Any], slot: int) -> tuple[float, float]:
    """(kp, kd) to put in rt/lowcmd for any slot, driven or not."""
    m = robot_cfg["motors"].get(slot)
    if m is None:
        m = robot_cfg.get("other_gains", {}).get(slot)
    if m is not None:
        return float(m["kp"]), float(m["kd"])
    d = robot_cfg["default_gains"]
    return float(d["kp"]), float(d["kd"])


def gripper_ratio(robot_cfg: dict[str, Any]) -> float:
    """Finger travel (m) per motor rad."""
    g = robot_cfg["gripper"]
    return g["finger_open"] / g["motor_open"]
