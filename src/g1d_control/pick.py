"""Joint waypoints of the bimanual pick, computed and checked entirely before anything is sent.

Sequence (both arms together): out to the side -> above the pre-grasps -> pre-grasps -> straight down onto the
walls -> close the grippers -> straight up by lift_height (`plan_pick`), then open in the air (the crate drops
back on the table) -> back along the approach axis, away from the crate (`plan_release`).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np

from .config import PROJECT_ROOT, Motor
from .grasp import Grasp
from .kinematics import ArmChain
from .transforms import make_transform, rpy_to_matrix

FLIP = make_transform(rpy_to_matrix([np.pi, 0.0, 0.0]))  # the gripper is symmetric about its approach axis


class PlanError(Exception):
    """No safe joint waypoints (unreachable pose, branch jump)."""


@dataclass(frozen=True)
class Waypoint:
    """One step of the pick: a label, the commanded target of every driven slot, the desired arm joints."""

    label: str
    targets: dict[int, float]  # sent to the bridge (gravity-compensated arm joints, grippers)
    desired: dict[int, float]  # arm joints the TCP must reach (IK solution)


def command(chain: ArmChain, q: np.ndarray, payload: float, cfg: dict[str, Any]) -> np.ndarray:
    """Position command that ends at q despite gravity: q + tau_gravity(q) / kp (Innocate's gains unchanged).

    Under a PD with stiffness kp the arm settles where kp (q_cmd - q) = tau_gravity(q): commanding q alone
    leaves the TCP several centimetres too low with kp = 80 / 40.

    Args:
        chain: Arm chain.
        q: Desired joint positions.
        payload: Mass held at the TCP (kg).
        cfg: config/pick.yaml (`gravity_compensation`).

    Returns:
        Commanded joint positions, within the limits.
    """
    if not cfg.get("gravity_compensation", True):
        return q
    kp = np.array([m.kp for m in chain.motors])
    return np.clip(q + chain.gravity_torques(q, payload) / kp, chain.lower, chain.upper)


def arm_chains(robot_cfg: dict[str, Any], motors: dict[int, Motor]) -> dict[str, ArmChain]:
    """Kinematic chains of both arms from config/robot.yaml `kinematics`.

    Args:
        robot_cfg: config/robot.yaml.
        motors: Driven slots.

    Returns:
        {"left": chain, "right": chain}.
    """
    kin = robot_cfg["kinematics"]
    return {side: ArmChain(PROJECT_ROOT / kin["urdf"], kin["base"], arm["tip"], kin["tcp_offset"],
                           [motors[s] for s in arm["slots"]])
            for side, arm in kin["arms"].items()}


def _line(a: np.ndarray, b: np.ndarray, n: int) -> list[np.ndarray]:
    """N poses from a (excluded) to b (included), same orientation as b."""
    out = []
    for k in range(1, n + 1):
        T = b.copy()
        T[:3, 3] = a[:3, 3] + (b[:3, 3] - a[:3, 3]) * k / n
        out.append(T)
    return out


def _solve(chain: ArmChain, targets: list[np.ndarray], seed: np.ndarray, cfg: dict[str, Any]) -> list[np.ndarray]:
    """IK of consecutive targets, each seeded by the previous solution; refuses errors and joint jumps."""
    tol, qs, q = cfg["ik_tolerance"], [], seed
    for i, T in enumerate(targets):
        if i == 0 and cfg.get("first_seeds", True):  # several seeds (local minima), then from the previous one
            rng = np.random.default_rng(0)
            seeds = [seed, np.zeros_like(seed), *rng.uniform(chain.lower, chain.upper, (32, len(seed)))]
            q_new, ep, er = min((chain.ik(T, s) for s in seeds), key=lambda r: r[1] + 0.1 * r[2])
        else:
            q_new, ep, er = chain.ik(T, q)
        if ep > tol["position"] or np.degrees(er) > tol["orientation_deg"]:
            raise PlanError(f"target {i} unreachable ({ep * 1000:.1f} mm, {np.degrees(er):.1f} deg)")
        if i > 0 and np.abs(q_new - q).max() > cfg["max_joint_step"]:
            raise PlanError(f"target {i}: joint jump of {np.abs(q_new - q).max():.2f} rad")
        qs.append(q_new)
        q = q_new
    return qs


def outside_window(T_torso_crate: np.ndarray, window: dict) -> str | None:
    """Why the crate is outside the window checked in simulation, or None.

    Args:
        T_torso_crate: Crate pose in the torso frame.
        window: config/pick.yaml `crate_window`.

    Returns:
        What to correct (e.g. "move it closer"), or None when inside.
    """
    x, y = T_torso_crate[:2, 3]
    yaw = np.degrees(np.arctan2(T_torso_crate[1, 0], T_torso_crate[0, 0]))  # crate x vs torso x
    yaw_error = abs((yaw - 90.0 + 90.0) % 180.0 - 90.0)  # crate x along torso +-y
    problems = []
    if not window["x"][0] <= x <= window["x"][1]:
        lo, hi = (v * 100 for v in window["x"])
        move = "move it closer" if x > window["x"][1] else "move it away"
        problems.append(f"distance {x * 100:.1f} cm, must be {lo:.0f} to {hi:.0f} cm ({move})")
    if not window["y"][0] <= y <= window["y"][1]:
        problems.append(f"lateral offset {y * 100:+.1f} cm, must be within +-{window['y'][1] * 100:.0f} cm")
    if yaw_error > window["yaw_deg"]:
        problems.append(f"turned by {yaw_error:.0f} deg, must be within +-{window['yaw_deg']} deg")
    return "; ".join(problems) or None


def plan_release(chains: dict[str, ArmChain], grasps: dict[str, Grasp], lifted: Waypoint, start: dict[int, float],
                 robot_cfg: dict[str, Any], cfg: dict[str, Any]) -> list[Waypoint]:
    """Waypoints after the hold: open in the air, then back along the approach axis by retreat_distance.

    Args:
        chains: Arm chains.
        grasps: Grasp poses in the torso frame.
        lifted: Last waypoint of `plan_pick` (crate lifted).
        start: Measured start pose (open position of the grippers).
        robot_cfg: config/robot.yaml.
        cfg: config/pick.yaml.

    Returns:
        Waypoints: "release" then "retreat" steps.

    Raises:
        PlanError: A pose is unreachable or the IK jumps between branches.
    """
    arms = robot_cfg["kinematics"]["arms"]
    opened = {**lifted.targets, **{a["gripper"]: start[a["gripper"]] for a in arms.values()}}
    out = [Waypoint("release", opened, lifted.desired)]
    joints = {}
    for side, chain in chains.items():
        q = np.array([lifted.desired[s] for s in arms[side]["slots"]])
        T = chain.fk(q)  # current TCP (keeps the orientation chosen by plan_pick)
        back = T.copy()
        back[:3, 3] -= cfg["retreat_distance"] * T[:3, 0]  # x of the TCP = approach direction
        n = max(1, int(np.ceil(cfg["retreat_distance"] / cfg["step"])))
        joints[side] = _solve(chain, _line(T, back, n), q, {**cfg, "first_seeds": False})
    for k in range(len(joints["right"])):
        targets, desired = dict(opened), {}
        for side, arm in arms.items():
            q = joints[side][k]
            desired.update(zip(arm["slots"], q.tolist(), strict=True))
            targets.update(zip(arm["slots"], command(chains[side], q, 0.0, cfg).tolist(), strict=True))
        out.append(Waypoint("retreat", targets, desired))
    return out


def plan_pick(chains: dict[str, ArmChain], grasps: dict[str, Grasp], start: dict[int, float],
              robot_cfg: dict[str, Any], cfg: dict[str, Any]) -> list[Waypoint]:
    """Joint waypoints of the pick.

    Args:
        chains: Arm chains.
        grasps: Grasp poses in the torso frame (g1d_control.grasp.plan_grasps).
        start: Measured start pose (gives the open position of the grippers).
        robot_cfg: config/robot.yaml.
        cfg: config/pick.yaml.

    Returns:
        Waypoints, in order.

    Raises:
        PlanError: A pose is unreachable or the IK jumps between branches.
    """
    arms = robot_cfg["kinematics"]["arms"]
    up = np.eye(4)
    up[2, 3] = cfg["above_height"]
    lift = np.eye(4)
    lift[2, 3] = cfg["lift_height"]

    def steps(a: np.ndarray, b: np.ndarray) -> int:
        return max(1, int(np.ceil(np.linalg.norm(b[:3, 3] - a[:3, 3]) / cfg["step"])))

    segments: dict[str, list[tuple[str, np.ndarray]]] = {}
    for side, g in grasps.items():
        above = up @ g.pregrasp
        segments[side] = [("above", above)]
        segments[side] += [("approach", T) for T in _line(above, g.pregrasp, steps(above, g.pregrasp))]
        segments[side] += [("descend", T) for T in _line(g.pregrasp, g.grasp, steps(g.pregrasp, g.grasp))]
        segments[side] += [("lift", T) for T in _line(g.grasp, lift @ g.grasp, steps(g.grasp, lift @ g.grasp))]
    n = {s: len(v) for s, v in segments.items()}
    if len(set(n.values())) != 1:
        raise PlanError(f"left and right paths differ in length: {n}")

    joints: dict[str, list[np.ndarray]] = {}
    for side, chain in chains.items():
        side_q = np.array(cfg["side_waypoint"][side])
        errors = []
        # The gripper is symmetric about its approach axis: first try the orientation that puts its top (wrist
        # camera, +z of the TCP) away from the robot, clear of the crate's near wall. Kept for the whole path.
        away = (segments[side][-1][1][:3, 2] @ np.array([1.0, 0.0, 0.0])) >= 0
        for flip in ((np.eye(4), FLIP) if away else (FLIP, np.eye(4))):
            try:
                joints[side] = [side_q] + _solve(chain, [T @ flip for _, T in segments[side]], side_q, cfg)
                break
            except PlanError as e:
                errors.append(str(e))
        else:
            raise PlanError(f"{side} arm: {' / '.join(errors)}")

    labels = ["side"] + [label for label, _ in segments["right"]]
    waypoints = []
    for k, label in enumerate(labels):
        closed = label == "lift"
        payload = cfg["payload_kg"] if closed else 0.0
        targets, desired = {}, {}
        for side, arm in arms.items():
            q = joints[side][k]
            desired.update(zip(arm["slots"], q.tolist(), strict=True))
            targets.update(zip(arm["slots"], command(chains[side], q, payload, cfg).tolist(), strict=True))
            targets[arm["gripper"]] = cfg["gripper_closed"] if closed else start[arm["gripper"]]
        if label == "lift" and waypoints[-1].label == "descend":  # close the grippers before lifting
            last = waypoints[-1]
            waypoints.append(Waypoint("close", {**last.targets, **{a["gripper"]: cfg["gripper_closed"]
                                                                  for a in arms.values()}}, last.desired))
        waypoints.append(Waypoint(label, targets, desired))
    return waypoints
