"""Are the measurement trajectories safe? Full simulation of the standing robot for several motor models (also pessimistic ones).
  python tests/test_measure_sim.py"""
import sys, pathlib
from concurrent.futures import ProcessPoolExecutor
R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "robot")]
import numpy as np, mujoco, measure as P
from nao.config import *; from nao.build_model import set_pose
#            kp  kd   d    fric  tf  kflex cflex
MOD = {"air": (110, 1.6, .01, .3, .003, 200, 1.), "loaded": (86, 2.5, .045, .32, .035, 91, .8), "weak damping": (90, 1.2, .025, .15, .025, 80, .3)}


def sim(a):
    mode, name = a; kp, kd, dl, fr, tf, kf, cf = MOD[name]; base, S = P.segments(mode)
    m = load_model(); D = mujoco.MjData(m); dof = np.array([m.joint(joint_of(x)).dofadr[0] for x in ACT]); qa = np.array([m.joint(joint_of(x)).qposadr[0] for x in ACT])
    roll = np.array(["Roll" in x or "Yaw" in x for x in ACT]); KP = np.full(17, float(kp)); KP[11:] = 20; m.dof_damping[dof] = np.where(roll, 1.7 * kd, kd); m.dof_damping[dof[11:]] = .8
    m.dof_frictionloss[dof[:11]] = fr; sj = [m.joint(x).id for x in ("LSolePitch", "LSoleRoll", "RSolePitch", "RSoleRoll")]; m.jnt_stiffness[sj] = kf; m.dof_damping[m.jnt_dofadr[sj]] = cf
    tm = np.array([motor(x)[0] for x in ACT]); h = .005; set_pose(m, D, np.array(base)); T = sum(s[0] for s in S); n0 = int(2 / h); n = int(T / h); K = np.array([P.traj(base, S, i * .02)[0] for i in range(int(T / .02) + 2)])
    u = np.zeros(17); w = 0; lim = 0
    for i in range(-n0, n):
        t = max(i * h - dl, 0) / .02; j = int(t); c = K[j] + (t - j) * (K[j + 1] - K[j])
        u += min(h / tf, 1) * (np.clip(KP * (c - D.qpos[qa]), -tm, tm) - u); D.ctrl[:17] = u; mujoco.mj_step(m, D)
        x = np.degrees(2 * max(abs(D.qpos[4]), abs(D.qpos[5])));
        if i == -1: x0 = x
        if i >= 0: w = max(w, x)
        if x > 40: return mode, name, 99.
    return mode, name, w


if __name__ == "__main__":
    with ProcessPoolExecutor(9) as ex: r = list(ex.map(sim, [(a, b) for a in P.STAND for b in MOD]))
    for x in r: print("%-8s %-16s max tilt %.1f deg" % x)
    assert max(x[2] for x in r) < 12, "too much tilt in the measurements"
