"""Convert Unitree's official G1-D URDF into the MJCF used by the simulator.

    python tools/urdf_to_mjcf.py            # writes sim/mjcf/g1d.xml

The URDF (assets/g1_d_description, unchanged copy of unitreerobotics/unitree_ros) stays the single source
of truth; this script regenerates the MJCF from it and from config/robot.yaml. Do not edit
sim/mjcf/g1d.xml by hand.

What the conversion adds on top of MuJoCo's URDF importer:
  * one torque actuator per DDS motor slot of config/robot.yaml ("m<slot>"): the simulator applies the
    PD law of rt/lowcmd itself, like the robot's motor drivers. Grippers: the actuator works in motor
    units (rad, N.m) through the gear ratio motor angle -> finger travel.
  * joints the robot holds by itself (base, lift, waist pitch): stiff "hold_*" actuators, set by the
    scenario, not reachable from DDS.
  * mobile base: planar joints (x, y, yaw), wheels and casters rigid.
  * lift stages and Dex1 fingers coupled by equalities.
  * the D435i (camera "d435_color" + a shell geom) on the link of config/robot.yaml; the simulator
    re-applies the configured pose at load time.
  * collision groups (no self-collision, robot <-> world contacts), TCP sites, a "home" keyframe.
"""

from __future__ import annotations

import re
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "assets/g1_d_description/g1_d_with_dex1_1.urdf"
OUT = ROOT / "sim/mjcf/g1d.xml"
MESHDIR_FROM_OUT = "../../assets/g1_d_description/meshes"

# Height of the AGV_link origin above the floor: lowest point of the drive wheel meshes (measured).
BASE_HEIGHT = 0.1113

ROBOT_CFG = ROOT / "config/robot.yaml"

ARM_JOINTS = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
# Rest pose of the right arm (same yaml); the left one is mirrored with mirror_joint_sign.
REST_Q_RIGHT = [0.09, 0.0, -0.2, 1.35, -0.19, 0.05, 0.05]
MIRROR_SIGN = [1, -1, -1, 1, -1, 1, -1]
GRIPPER_OPEN = 0.041

# Robot geoms: contype 2 / conaffinity 1. World geoms (scene): contype 1 / conaffinity 3.
# -> robot <-> world and world <-> world collide, robot <-> robot does not.
ROBOT_CONTYPE, ROBOT_CONAFFINITY = "2", "1"
NO_COLLISION_BODIES = re.compile(r"(Wheel|Caster|Lidar|Agv_depth)")  # rigid visuals, base held by its joints

JAW_X0 = 0.015  # m, beyond the rack of a Dex1 finger (finger link frame)
TCP_OFFSET = "0.105 0 0"  # in <side>_dex1_base_link, between the fingertips


def load_urdf() -> mujoco.MjModel:
    text = URDF.read_text()
    compiler = (f'<mujoco><compiler meshdir="{URDF.parent / "meshes"}" discardvisual="false" '
                'fusestatic="false" strippath="true" balanceinertia="true"/></mujoco>')
    text = re.sub(r"<mujoco>.*?</mujoco>", compiler, text, count=1, flags=re.S)
    return mujoco.MjModel.from_xml_string(text)


def sub(parent: ET.Element, tag: str, **attrib: str) -> ET.Element:
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrib.items()})


def jaw_boxes(model: mujoco.MjModel) -> dict[str, tuple[list[float], list[float]]]:
    """Box (centre, half sizes) around the jaw of each Dex1 finger, in the finger link frame.

    A finger is an L: rack + jaw. MuJoCo collides meshes by their convex hull, which spans the gap between the
    jaws and would keep any wall out of the gripper: the collision of a finger is its jaw only (vertices beyond
    the rack, x > JAW_X0 in the finger frame).
    """
    out = {}
    for b in range(model.nbody):
        name = model.body(b).name
        if "dex1_finger_link" not in name:
            continue
        for g in range(model.ngeom):
            is_mesh = model.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
            if model.geom_bodyid[g] != b or model.geom_contype[g] == 0 or not is_mesh:
                continue
            mid = model.geom_dataid[g]
            v = model.mesh_vert[model.mesh_vertadr[mid]:model.mesh_vertadr[mid] + model.mesh_vertnum[mid]]
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, model.geom_quat[g])
            v = v @ R.reshape(3, 3).T + model.geom_pos[g]
            jaw = v[v[:, 0] > JAW_X0]
            lo, hi = jaw.min(axis=0), jaw.max(axis=0)
            out[name] = (((lo + hi) / 2).tolist(), ((hi - lo) / 2).tolist())
    return out


def main() -> None:
    cfg = yaml.safe_load(ROBOT_CFG.read_text())
    model = load_urdf()
    raw = OUT.with_suffix(".raw.xml")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    mujoco.mj_saveLastXML(str(raw), model)
    tree = ET.parse(raw)
    raw.unlink()
    root = tree.getroot()
    root.set("model", "g1d")

    compiler = root.find("compiler")
    compiler.set("meshdir", MESHDIR_FROM_OUT)
    compiler.set("autolimits", "true")

    world = root.find("worldbody")
    body_by_name = {b.get("name"): b for b in world.iter("body")}

    jaws = jaw_boxes(model)

    # --- geoms: visual group 1 (already), collision group 3 (hidden by default) -------------------
    for body in root.iter("body"):
        name = body.get("name")
        for geom in body.findall("geom"):
            if geom.get("contype") == "0":  # visual geom from the importer
                continue
            if NO_COLLISION_BODIES.search(name):
                body.remove(geom)
                continue
            if name in jaws:  # Dex1 finger: jaw box instead of the convex hull of the L-shaped mesh
                centre, half = jaws[name]
                for k in ("mesh", "quat"):
                    geom.attrib.pop(k, None)
                geom.set("type", "box")
                geom.set("pos", " ".join(f"{c:.5f}" for c in centre))
                geom.set("size", " ".join(f"{h:.5f}" for h in half))
                geom.set("friction", "1.0 0.005 0.0001")
            geom.set("group", "3")
            geom.set("contype", ROBOT_CONTYPE)
            geom.set("conaffinity", ROBOT_CONAFFINITY)
            geom.attrib.pop("rgba", None)

    # The URDF has the collisions of the lift's moving stages commented out: use their meshes.
    for name in ("LZ_mt_Link", "LZ_it_Link"):
        body = body_by_name[name]
        if not any(g.get("contype") != "0" for g in body.findall("geom")):
            visual = body.find("geom")
            geom = ET.Element("geom", type="mesh", mesh=visual.get("mesh"), group="3",
                              contype=ROBOT_CONTYPE, conaffinity=ROBOT_CONAFFINITY)
            body.insert(list(body).index(visual) + 1, geom)

    # --- wheels / casters: rigid (base is driven kinematically) --------------------------------
    for body in root.iter("body"):
        for joint in body.findall("joint"):
            if re.search(r"(Wheel|Caster)", joint.get("name")):
                body.remove(joint)

    # --- planar mobile base ----------------------------------------------------------------------
    base = body_by_name["AGV_link"]
    base.set("pos", f"0 0 {BASE_HEIGHT}")
    planar = [ET.Element("joint", name="base_x", type="slide", axis="1 0 0", damping="0"),
              ET.Element("joint", name="base_y", type="slide", axis="0 1 0", damping="0"),
              ET.Element("joint", name="base_yaw", type="hinge", axis="0 0 1", damping="0")]
    for i, j in enumerate(planar):
        base.insert(i + 1, j)  # after <inertial>

    # --- joint dynamics ---------------------------------------------------------------------------
    for joint in root.iter("joint"):
        n = joint.get("name")
        if n.startswith("base_"):
            continue
        if n.startswith("LZ_"):
            # URDF effort = 500 N per stage, but the single actuator on the lower stage carries both
            # stages and the upper body (~35 kg): the limit is the actuator's forcerange instead.
            joint.attrib.pop("actuatorfrcrange", None)
        joint.set("armature", "0.01")
        joint.set("damping", "0.5" if "finger" not in n else "1")
        if "finger" not in n:
            # Geared motors hold a released arm by friction (Unitree's rest pose barely drifts on the robot).
            joint.set("frictionloss", "0.3")

    # --- sites and cameras ------------------------------------------------------------------------
    for side in ("left", "right"):
        sub(body_by_name[f"{side}_dex1_base_link"], "site", name=f"{side}_tcp", pos=TCP_OFFSET,
            size="0.01", rgba="1 0 0 1", group="4")
    sub(base, "site", name="base_frame", size="0.02", rgba="0 1 0 1", group="4")
    # D435i: placeholder pose here, the simulator applies config/robot.yaml at load time.
    cam_parent = body_by_name[cfg["camera"]["parent"]]
    sub(cam_parent, "camera", name="d435_color", pos="0.1 0 0.25", xyaxes="0 -1 0 0 0 1", fovy="42.6")
    # D435 body: 90 x 25 x 25 mm, the colour imager ~ on its front face.
    sub(cam_parent, "geom", name="d435_shell", type="box", size="0.0125 0.045 0.0125", pos="0.0875 0 0.25",
        rgba="0.15 0.15 0.17 1", contype="0", conaffinity="0", group="1", density="0")

    # --- couplings --------------------------------------------------------------------------------
    eq = sub(root, "equality")
    sub(eq, "joint", name="lift_coupling", joint1="LZ_it_Joint", joint2="LZ_mt_Joint", polycoef="0 1 0 0 0")
    for side in ("left", "right"):
        sub(eq, "joint", name=f"{side}_gripper_coupling", joint1=f"{side}_dex1_finger_joint_2",
            joint2=f"{side}_dex1_finger_joint_1", polycoef="0 1 0 0 0")

    # --- actuators --------------------------------------------------------------------------------
    act = sub(root, "actuator")
    # Held by the robot itself (scenario values, not reachable from DDS).
    sub(act, "velocity", name="hold_base_x", joint="base_x", kv="2000", forcerange="-2000 2000")
    sub(act, "velocity", name="hold_base_y", joint="base_y", kv="2000", forcerange="-2000 2000")
    sub(act, "velocity", name="hold_base_yaw", joint="base_yaw", kv="500", forcerange="-500 500")
    # Lift: one actuator on the lower stage, half of the height per stage (0..0.21 each, 0..0.42 m total).
    # Stiff (screw-driven column): ~500 N of load -> 2.5 mm of static error per stage.
    sub(act, "position", name="hold_lift", joint="LZ_mt_Joint", kp="200000", kv="20000", ctrlrange="0 0.21",
        forcerange="-3000 3000")
    sub(act, "position", name="hold_waist_pitch", joint="Yaw_Joint", kp="2000", kv="100",
        ctrlrange="-0.04363 2.3562", forcerange="-80 80")
    # DDS motor slots: the motor driver's law  tau = kp (q* - q) + kd (dq* - dq) + tau_ff  as an affine
    # actuator: force = kp * ctrl - kp * q - kd * dq + (kd dq* + tau_ff), ctrl = q*. The simulator writes
    # kp / kd / bias from rt/lowcmd; MuJoCo integrates the kd term implicitly (stable for any gain).
    # Grippers: gear = motor rad per m of finger travel, so q, ctrl, kp, kd and the force are in motor units.
    joint_effort = {j.get("name"): j.get("actuatorfrcrange") for j in world.iter("joint")}
    ratio = cfg["gripper"]["finger_open"] / cfg["gripper"]["motor_open"]  # m of finger travel per motor rad
    for slot, motor in sorted(cfg["motors"].items()):
        joint = motor["joint"]
        lo, hi = (float(v) for v in joint_effort[joint].split())
        gear = 1.0
        if motor.get("gripper"):
            gear = 1 / ratio
            lo, hi = lo / gear, hi / gear  # finger force limit (N) -> motor torque (N.m)
        sub(act, "general", name=f"m{slot}", joint=joint, gear=f"{gear:.6g}", gaintype="fixed", biastype="affine",
            gainprm="0", biasprm="0 0 0", forcerange=f"{lo:.6g} {hi:.6g}")

    # --- home keyframe ----------------------------------------------------------------------------
    rest = {"right": REST_Q_RIGHT, "left": [s * q for s, q in zip(MIRROR_SIGN, REST_Q_RIGHT, strict=True)]}
    qpos_named = {f"{side}_{jn}_joint": rest[side][i] for side in rest for i, jn in enumerate(ARM_JOINTS)}
    for side in ("left", "right"):
        qpos_named[f"{side}_dex1_finger_joint_1"] = GRIPPER_OPEN
        qpos_named[f"{side}_dex1_finger_joint_2"] = GRIPPER_OPEN
    joints_in_order = [j.get("name") for j in world.iter("joint")]  # all 1-dof here
    qpos = [qpos_named.get(n, 0.0) for n in joints_in_order]
    key = sub(root, "keyframe")
    sub(key, "key", name="home", qpos=" ".join(f"{v:g}" for v in qpos))

    ET.indent(tree, space="  ")
    header = ("<!-- GENERATED by tools/urdf_to_mjcf.py from assets/g1_d_description/g1_d_with_dex1_1.urdf."
              " Do not edit by hand. -->\n")
    OUT.write_text(header + ET.tostring(root, encoding="unicode") + "\n")

    m = mujoco.MjModel.from_xml_path(str(OUT))  # sanity check
    print(f"wrote {OUT.relative_to(ROOT)}: {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators, "
          f"{m.ncam} cameras, mass {m.body_subtreemass[0]:.1f} kg")


if __name__ == "__main__":
    main()
