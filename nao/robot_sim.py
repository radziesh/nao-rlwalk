"""Reference simulation (CPU, MuJoCo) with the realistic NAO drive. Parameters: nao/drive.json (python -m nao.ident_stand).

tau* = tsat*tanh((kp*e + ki*integral e)/tsat),  e = target(t-d) - q;   tau: first-order lag tf;   kd = back-EMF (joint damping)
gearbox friction = fric + mu*|tau| + fst*exp(-(dq/vs)^2)  (Stribeck: the joint sticks at rest);  behind the encoder a compliant foot (kflex, cflex) and pelvis (kflex_h)."""
import json
import numpy as np, mujoco
from .config import *
from .build_model import set_pose

NAMES = ["kp", "kd", "d", "tf", "fric", "mu", "arm", "kflex", "cflex", "tilt", "solref", "fst", "vs", "ki", "tsat", "kp_h", "kflex_h", "kp_r", "kd_r", "kflex_r"]
BOUNDS = dict(kp=(30, 250), kd=(.05, 4), d=(0, .05), tf=(.001, .05), fric=(.01, 1.2), mu=(0, .5), arm=(.006, .04), kflex=(30, 500), cflex=(.01, 3),
              tilt=(-.03, .03), solref=(.011, .05), fst=(0, 2.), vs=(.03, .6), ki=(0, 200), tsat=(1.2, 9), kp_h=(.3, 2), kflex_h=(40, 600), kp_r=(.4, 2.5), kd_r=(.4, 3), kflex_r=(.3, 4))   # *_r: multiplier for Roll/Yaw
NOM = dict(kp=110, kd=1.6, d=.012, tf=.012, fric=.3, mu=.1, arm=.012, kflex=150, cflex=.5, tilt=0, solref=.012, fst=.5, vs=.1, ki=20, tsat=4, kp_h=1, kflex_h=300, kp_r=1., kd_r=1.7, kflex_r=1.)
HIPFLEX = ["LHipFlex", "RHipFlex"]
SOLE = ["LSolePitch", "LSoleRoll", "RSolePitch", "RSoleRoll"]
TMAX = np.array([motor(a)[0] for a in ACT]); ISROLL = np.array(["Roll" in a or "Yaw" in a for a in ACT])


class Sim:
    def __init__(self, p=None, q0=None, h=.005):
        p = {**NOM, **(p or {})}; self.p = p; self.h = h
        m = self.m = load_model(); m.opt.timestep = h; d = self.d = mujoco.MjData(m)
        J = [m.joint(joint_of(a)) for a in ACT]; self.dof = np.array([j.dofadr[0] for j in J]); self.qa = np.array([j.qposadr[0] for j in J])
        r = m.joint("RHipYawPitch").dofadr[0]; self.leg = self.dof[:11]
        self.kp = np.where(ISROLL, p["kp"] * p["kp_r"], p["kp"]); self.kp[[2, 7]] *= p["kp_h"]; self.kp[11:] = 20; self.ts = np.minimum(np.where(ISROLL, 1.54, 1.) * p["tsat"], TMAX); self.ts[11:] = TMAX[11:]
        kd = np.where(ISROLL, p["kd"] * p["kd_r"], p["kd"]); kd[11:] = .8; m.dof_damping[self.dof] = kd
        m.dof_armature[self.leg] = p["arm"]; m.dof_armature[r] = .002; m.dof_frictionloss[r] = 0; m.dof_damping[r] = .05
        s = [m.joint(x).id for x in SOLE]; m.jnt_stiffness[s] = p["kflex"] * np.array([1, p["kflex_r"]] * 2); m.dof_damping[m.jnt_dofadr[s]] = p["cflex"]
        m.geom_solref[[m.geom(x).id for x in ("floor", "l_foot", "r_foot")]] = [p["solref"], 1]
        g = m.opt.gravity[2]; m.opt.gravity[:] = [g * np.sin(p["tilt"]), 0, g * np.cos(p["tilt"])]
        q0 = DEFAULT if q0 is None else np.asarray(q0, float); set_pose(m, d, q0)
        self.u = np.zeros(17); self.I = np.zeros(17); s = [m.joint(x).id for x in HIPFLEX]; m.jnt_stiffness[s] = p["kflex_h"]; m.dof_damping[m.jnt_dofadr[s]] = p["cflex"]; self.buf = [q0.copy()] * (int(round(p["d"] / h)) + 1); self.al = min(h / p["tf"], 1.)

    def step(self, target):
        """target: setpoint inside the DCM at this moment (after interpolation)."""
        p, d = self.p, self.d; self.buf.append(np.array(target)); e = self.buf.pop(0) - d.qpos[self.qa]
        self.I[:11] += p["ki"] * self.h * e[:11]; self.I = np.clip(self.I, -.5 * self.ts, .5 * self.ts)
        self.u += self.al * (self.ts * np.tanh((self.kp * e + self.I) / self.ts) - self.u); d.ctrl[:17] = self.u
        self.m.dof_frictionloss[self.leg] = p["fric"] + p["mu"] * np.abs(self.u[:11]) + p["fst"] * np.exp(-(d.qvel[self.leg] / p["vs"]) ** 2); mujoco.mj_step(self.m, d)

    @property
    def q(self): return self.d.qpos[self.qa].copy()
    @property
    def gyro(self): return self.d.qvel[3:6].copy()
    def tilt(self):
        w, x, y, z = self.d.qpos[3:7]; return np.array([np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))])
