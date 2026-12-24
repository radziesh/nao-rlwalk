"""Identification in the air (measure_joints.csv): kp, kd, delay, friction of each leg joint.  python -m nao.ident_air"""
import json
from concurrent.futures import ProcessPoolExecutor
import numpy as np, pandas as pd, mujoco
from .config import *
from .build_model import set_pose
from .chain import dcm_setpoint
QJ = np.array([0, .15, -.28, .54, -.26, 0, -.15, -.28, .54, -.26, 0, 1.5, .45, -.45, 1.5, -.45, .45])


def fit(j):
    d = pd.read_csv(DATA / "measure_joints.csv"); t = d.t_ms.values / 1e3; a = LEGS[j]
    c, q = d["cmd_" + a].values, d["q_" + a].values
    k = np.where(np.abs(c - QJ[j]) > 1e-4)[0]; w = slice(max(k[0] - 10, 0), k[-1] + 20); t, c, q = t[w], c[w], q[w]
    m = load_model(); D = mujoco.MjData(m); set_pose(m, D, QJ)
    M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, D, M) if mujoco.__version__ < "3.9" else mujoco.mj_fullM(m, D, M)
    i = m.joint(joint_of(a)).dofadr[0]; ii = [i] + ([m.joint("RHipYawPitch").dofadr[0]] if j == 0 else [])
    I0 = sum(M[x, x] - m.dof_armature[x] for x in ii)
    def grav(x):
        qq = QJ.copy(); qq[j] = x; set_pose(m, D, qq); return sum(D.qfrc_bias[x_] for x_ in ii)
    g0 = grav(QJ[j]); g1 = (grav(QJ[j] + .05) - grav(QJ[j] - .05)) / .1
    rng = np.random.default_rng(j); tm, w0 = motor(a); kde = tm / w0; N = 600; h = .0025
    def cost(P):
        kp, kd, dl, fr, ar = P.T; T = np.arange(t[0], t[-1], h); dg = np.round(dl / h).astype(int)
        s = dcm_setpoint(t, c, .04, T); n = len(kp); x = np.full(n, q[0]); v = np.zeros(n); at = np.searchsorted(T, t).clip(max=len(T) - 1); out = np.zeros((len(T), n)); I = I0 + ar
        off = np.median(q[:5]) - c[0]
        for z in range(len(T)):
            e = s[np.maximum(z - dg, 0)] + off - x
            u = np.clip(kp * e, -tm, tm) - (g0 + g1 * (x - QJ[j]))
            v1 = (v + h * u / I) / (1 + h * kd / I); dv = h * fr / (I + h * kd)
            v = np.sign(v1) * np.maximum(np.abs(v1) - dv, 0); x = x + h * v; out[z] = x
        r = out[at] - q[:, None]; r = r - np.median(r, 0); return np.sqrt((r ** 2).mean(0))
    lo = np.array([8, .15 * kde, 0, 0, .002]); hi = np.array([150, 1.6 * kde, .05, .6, .03]); P = lo + (hi - lo) * rng.random((N, 5))
    for it in range(5):
        C = cost(P); b = P[np.argsort(C)[:40]]; best, cb = b[0], C.min()
        P = np.clip(b[rng.integers(40, size=N)] + rng.normal(size=(N, 5)) * b.std(0) * .6, lo, hi); P[0] = best
    b0 = cost(np.array([best * [1, 1, 0, 1, 1]]))[0]
    return a, dict(kp=best[0], kd=best[1], kd_emf=kde, d_ms=best[2] * 1e3, friction=best[3], arm=best[4], kd_kp_ms=1e3 * best[1] / best[0], rms_deg=np.degrees(cb), rms_no_delay=np.degrees(b0))


if __name__ == "__main__":
    with ProcessPoolExecutor(11) as ex: R = dict(ex.map(fit, range(11)))
    print(pd.DataFrame(R).T.round(3).to_string()); (ROOT / "robot_data/ident_air.json").write_text(json.dumps(R, indent=1))
