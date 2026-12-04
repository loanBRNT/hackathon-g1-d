"""Arm kinematics from Unitree's URDF: forward kinematics and inverse kinematics of the TCP (numpy only).

Chains start at torso_link (frame of the grasp poses), so the lift and waist pitch do not enter. The waist yaw
(slot 12) is held, not used by the IK. Joint limits are those of config/robot.yaml (tighter than the URDF).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .config import Motor
from .transforms import make_transform, rpy_to_matrix


@dataclass(frozen=True)
class Joint:
    """One URDF joint of a chain."""

    name: str
    origin: np.ndarray       # 4x4, parent link -> joint frame at q = 0
    axis: np.ndarray | None  # unit axis in the joint frame; None for a fixed joint


def _rotation(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * k @ k


def rotation_error(R_target: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Rotation vector taking R to R_target, in the base frame.

    Args:
        R_target: Target rotation.
        R: Current rotation.

    Returns:
        (3,) axis * angle (rad).
    """
    E = R_target @ R.T
    angle = np.arccos(np.clip((np.trace(E) - 1) / 2, -1.0, 1.0))
    v = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
    if angle < 1e-9:
        return np.zeros(3)
    if np.pi - angle < 1e-6:  # 180 deg: axis from the symmetric part
        w, V = np.linalg.eigh((E + np.eye(3)) / 2)
        return V[:, np.argmax(w)] * angle
    return v * angle / (2 * np.sin(angle))


class ArmChain:
    """Kinematic chain base_link -> tip link of one arm, with a fixed TCP offset."""

    def __init__(self, urdf: str | Path, base: str, tip: str, tcp_offset, motors: list[Motor]):
        """Read the chain from the URDF.

        Args:
            urdf: URDF file.
            base: First link (torso_link).
            tip: Last link (<side>_dex1_base_link).
            tcp_offset: TCP position in the tip link (m).
            motors: The arm's motors in chain order (slots, joint names, limits).
        """
        root = ET.parse(urdf).getroot()
        joints = {j.find("child").get("link"): j for j in root.iter("joint")}
        inertials = {}
        for link in root.iter("link"):
            inertial = link.find("inertial")
            if inertial is not None:
                o = inertial.find("origin")
                com = [float(v) for v in o.get("xyz").split()] if o is not None else [0.0, 0.0, 0.0]
                inertials[link.get("name")] = (float(inertial.find("mass").get("value")), np.array(com))
        chain, link = [], tip
        while link != base:
            if link not in joints:
                raise ValueError(f"{tip} is not below {base} in {urdf}")
            j = joints[link]
            origin = j.find("origin")
            xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()] if origin is not None else [0, 0, 0]
            rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()] if origin is not None else [0, 0, 0]
            axis = None
            if j.get("type") in ("revolute", "continuous"):
                axis = np.array([float(v) for v in j.find("axis").get("xyz").split()])
                axis /= np.linalg.norm(axis)
            chain.append(Joint(j.get("name"), make_transform(rpy_to_matrix(rpy), xyz), axis))
            link = j.find("parent").get("link")
        self.joints = chain[::-1]
        # Mass and centre of mass carried after each joint of the chain (the link it moves), plus the gripper
        # (links below the tip: fingers at q = 0, camera) lumped into the tip link.
        children = [joints[name].find("child").get("link") for name in self._chain_children(joints, tip, base)]
        self.masses = [inertials.get(c, (0.0, np.zeros(3))) for c in children]
        self.masses[-1] = self._lump_below(root, tip, inertials)
        self.tcp = make_transform(t=tcp_offset)
        self.motors = motors
        names = [j.name for j in self.joints if j.axis is not None]
        if names != [m.joint for m in motors]:
            raise ValueError(f"chain joints {names} differ from the motors {[m.joint for m in motors]}")
        self.lower = np.array([m.lower for m in motors])
        self.upper = np.array([m.upper for m in motors])

    @staticmethod
    def _chain_children(joints: dict, tip: str, base: str) -> list[str]:
        """Child links of the chain joints, base to tip."""
        out, link = [], tip
        while link != base:
            out.append(link)
            link = joints[link].find("parent").get("link")
        return out[::-1]

    @staticmethod
    def _lump_below(root: ET.Element, tip: str, inertials: dict) -> tuple[float, np.ndarray]:
        """Mass and centre of mass (tip frame) of the tip link and every link below it, joints at 0."""
        by_parent: dict[str, list[ET.Element]] = {}
        for j in root.iter("joint"):
            by_parent.setdefault(j.find("parent").get("link"), []).append(j)
        total, moment, stack = 0.0, np.zeros(3), [(tip, np.eye(4))]
        while stack:
            link, T = stack.pop()
            m, com = inertials.get(link, (0.0, np.zeros(3)))
            total += m
            moment += m * (T[:3, :3] @ com + T[:3, 3])
            for j in by_parent.get(link, []):
                o = j.find("origin")
                xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
                rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
                stack.append((j.find("child").get("link"), T @ make_transform(rpy_to_matrix(rpy), xyz)))
        return total, (moment / total if total else np.zeros(3))

    def gravity_torques(self, q: np.ndarray, payload: float = 0.0,
                        gravity: np.ndarray = np.array([0.0, 0.0, -9.81])) -> np.ndarray:  # noqa: B008
        """Joint torques that hold the arm still against gravity (base link upright).

        Args:
            q: Joint positions, chain order.
            payload: Extra mass at the TCP (kg), e.g. half of the crate.
            gravity: Gravity in the base frame (m/s2).

        Returns:
            (N,) torques (N.m), the sign of the joint axes.
        """
        T, axes, origins, coms, i = np.eye(4), [], [], [], 0
        for j, (m, com) in zip(self.joints, self.masses, strict=True):
            T = T @ j.origin
            if j.axis is not None:
                axes.append(T[:3, :3] @ j.axis)
                origins.append(T[:3, 3].copy())
                T = T @ make_transform(_rotation(j.axis, q[i]))
                i += 1
            coms.append((len(axes), m, T[:3, :3] @ com + T[:3, 3]))
        coms.append((len(axes), payload, (T @ self.tcp)[:3, 3]))
        tau = np.zeros(len(axes))
        for k, (a, p) in enumerate(zip(axes, origins, strict=True)):
            for n_before, m, c in coms:
                if n_before > k:  # moved by joint k
                    tau[k] -= a @ np.cross(c - p, m * gravity)
        return tau

    def fk(self, q: np.ndarray, *, jacobian: bool = False):
        """TCP pose in the base link (and its 6xN Jacobian in the base frame).

        Args:
            q: Joint positions, chain order.
            jacobian: Also return the Jacobian [linear; angular].

        Returns:
            4x4 T_base_tcp, or (T_base_tcp, J).
        """
        T = np.eye(4)
        axes, origins, i = [], [], 0
        for j in self.joints:
            T = T @ j.origin
            if j.axis is not None:
                axes.append(T[:3, :3] @ j.axis)
                origins.append(T[:3, 3].copy())
                T = T @ make_transform(_rotation(j.axis, q[i]))
                i += 1
        T = T @ self.tcp
        if not jacobian:
            return T
        J = np.zeros((6, len(axes)))
        for k, (a, p) in enumerate(zip(axes, origins, strict=True)):
            J[:3, k] = np.cross(a, T[:3, 3] - p)
            J[3:, k] = a
        return T, J

    def ik(self, target: np.ndarray, seed: np.ndarray, *, iterations: int = 300, damping: float = 0.05,
           rot_weight: float = 0.3) -> tuple[np.ndarray, float, float]:
        """Damped least squares IK of the TCP, joints clipped to their limits.

        Args:
            target: 4x4 target T_base_tcp.
            seed: Initial joint positions.
            iterations: Maximum iterations.
            damping: Damping (m).
            rot_weight: Metres per radian of orientation error.

        Returns:
            (q, position error in m, orientation error in rad).
        """
        q = np.clip(np.asarray(seed, float), self.lower, self.upper)
        for _ in range(iterations):
            T, J = self.fk(q, jacobian=True)
            e = np.concatenate([target[:3, 3] - T[:3, 3], rot_weight * rotation_error(target[:3, :3], T[:3, :3])])
            if np.linalg.norm(e[:3]) < 5e-4 and np.linalg.norm(e[3:]) < rot_weight * 3e-3:
                break
            Jw = J.copy()
            Jw[3:] *= rot_weight
            dq = Jw.T @ np.linalg.solve(Jw @ Jw.T + damping**2 * np.eye(6), e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), self.lower, self.upper)
        T = self.fk(q)
        return q, float(np.linalg.norm(target[:3, 3] - T[:3, 3])), float(
            np.linalg.norm(rotation_error(target[:3, :3], T[:3, :3])))
