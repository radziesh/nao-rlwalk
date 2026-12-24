"""Shared project constants (joint order, pose, ranges). Source: ROBOT_DATA.md section 3."""
import pathlib
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
XML = ROOT / "nao" / "nao_v5.xml"
DATA = ROOT / "robot_data"                      # your own robot measurements (robot/measure.py), not in the repository


def load_model():
    """MuJoCo model of the robot. The visual meshes (assets/, made by python -m nao.meshes from a local Choregraphe install)
    are optional: they have no mass and no collisions, so without them the model is loaded with those geoms removed."""
    import mujoco
    if (ROOT / "assets/Torso.stl").exists(): return mujoco.MjModel.from_xml_path(str(XML))
    import xml.etree.ElementTree as E
    r = E.parse(XML).getroot(); par = {c: p for p in r.iter() for c in p}
    for g in list(r.iter("geom")):
        if g.get("type") == "mesh": par[g].remove(g)
    a = r.find("asset")
    for m in list(a.findall("mesh")): a.remove(m)
    r.find("compiler").attrib.pop("meshdir", None)
    return mujoco.MjModel.from_xml_string(E.tostring(r, encoding="unicode"))

LEGS = ["HipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
        "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll"]
ARMS = ["LShoulderPitch", "LShoulderRoll", "LElbowRoll", "RShoulderPitch", "RShoulderRoll", "RElbowRoll"]
ACT = LEGS + ARMS
DEFAULT = np.array([0, 0, -.28, .54, -.26, 0, 0, -.28, .54, -.26, 0, 1.5, .16, -.45, 1.5, -.16, .45])
LO = np.array([-.70, -.35, -1.45, -.05, -1.10, -.36, -.60, -1.45, -.05, -1.10, -.36, .2, .05, -1.4, .2, -1.2, .06])
HI = np.array([.60, .60, .45, 1.90, .85, .36, .35, .45, 1.90, .85, .36, 2.05, 1.2, -.06, 2.05, -.05, 1.4])
FIXED = {"HeadYaw": 0., "HeadPitch": 0., "LElbowYaw": -1.25, "RElbowYaw": 1.25}  # wrists and hands welded


def joint_of(a):
    """HipYawPitch is a single motor: it drives the left joint, the right one is coupled by an equality."""
    return "LHipYawPitch" if a == "HipYawPitch" else a


# Motor: stall torque [Nm] * gear ratio * efficiency; no-load speed [rad/s] (motors_h25.html)
_M1, _M3 = (0.068, 8300 * np.pi / 30), (0.0143, 10700 * np.pi / 30)


def motor(a):
    """(stall torque at the joint, no-load speed at the joint) for an ideal gearbox."""
    if a in LEGS:
        r = 130.85 if "Pitch" in a and "Yaw" not in a else 201.3
        return _M1[0] * r, _M1[1] / r
    r = 150.27 if "ShoulderPitch" in a else 173.22
    return _M3[0] * r, _M3[1] / r

# ---------------------------------------------------------------- policy
NA, NLEG = 17, 11
PHYS_DT, DECIM = .005, 4
CTRL_DT = PHYS_DT * DECIM
GAIT_HZ, GAIT_FWD, GAIT_SIDE, SWING = 1.0, .25, -.0001, .40      # side steps: 1 Hz like standing turns (-.15 = 0.85 Hz needed 8 cm steps for 0.07 m/s and only reached 0.027; +.35 = 1.35 Hz shuffled), lift - move - put down, then the other foot (was +.35: shuffled)
RAMP = 30            # control steps (0.6 s) over which the gait clock rises from half to full rate after standing       # step cycles per second (backward, turning); added when walking forward / sideways = shorter steps. Stored with each policy.
ACTION_SCALE = np.array([.20] + [.20, .35, .35, .35, .20] * 2 + [.6, .4, .45] * 2)
ANKLES = [4, 5, 9, 10]
LEG_GAP, ARM_GAP = -.04, .26
CMD_LO, CMD_HI = np.array([-.12, -.07, -.6]), np.array([.30, .07, .6])
CMD_SLEW = np.array([.006, .005, .03])            # per 20 ms step (halving it in runs/real2 did not shorten the first step)
TURN_SLOW = .4
# Quiet standing: after QUIET steps without a disturbance, smooth transition (UP steps) to a frozen, symmetric mean of the policy's pose;
# a disturbance hands control back to the policy within DOWN steps. If the feet are displaced the policy keeps standing (no more homing steps:
# the user wants no repositioning steps after a push; HOMING is kept only for older policies' constants).
# Frozen pose: soles parallel to the torso (AnkleRoll = -HipRoll + FLAT_AR): averaged policy poses tilted the feet onto their inner edges.
QUIET, HOMING, SW_UP, SW_DOWN = 100, 100, 75, 10      # SW_DOWN 5 -> 10: the hand-back jerked HipYawPitch (rlwalk_log_push9_2)
Q_W, Q_A, HYP_STAND = .25, .10, -.08      # .6/.35 until push9: a 0.5 rad/s push did not wake the frozen pose (stiff)
               # disturbance thresholds [rad/s], [rad]; HipYawPitch in the frozen pose
STAND = np.array(__import__("json").loads((ROOT / "nao/stand.json").read_text())) if (ROOT / "nao/stand.json").exists() else DEFAULT.copy()

# Observation frame: gyro 3, acc/g 3, angle 2, q-DEFAULT 17, dq 17, currents 11, feet loaded 2, bumpers 2, previous action 17, command 3, clock 2
S_GYRO, S_QD, S_CUR, S_CMD = .25, .1, .5, np.array([4., 4., 1.5])
IQ, IDQ, ICUR, ICT, IBU, IACT, ICMD, ICLK, FRAME = 8, 25, 42, 53, 55, 57, 74, 77, 79
HIST = 6
OBS = FRAME * HIST
MIRROR_IDX = np.array([0, 6, 7, 8, 9, 10, 1, 2, 3, 4, 5, 14, 15, 16, 11, 12, 13])
MIRROR_SGN = np.array([-1. if "Roll" in a else 1. for a in ACT])
