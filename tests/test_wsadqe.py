"""The most important test before the robot: the policy's C code on the model fitted to the robot (CPU), WSADQE scenario + pushes.
  python tests/test_wsadqe.py build/x/policy.dll [--plot file.png]"""
import json, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
R = pathlib.Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R))
import numpy as np
from nao.config import *
from nao.robot_sim import Sim, NOM
from nao.export import CPolicy
from nao.scenario import KEYS as S_KEYS, PUSH, velocity

A = json.loads((R / "nao/drive.json").read_text()); B = json.loads((R / "nao/drive_resonance.json").read_text())
MOD = {"full": A, "resonance": B, "worse": {**B, "d": B["d"] + .010, "kd": B["kd"] * .7, "fst": B["fst"] * 1.8}}      # "worse": pessimistic margin
KEYS = [(t, tuple(velocity(k))) for t, k in S_KEYS]
PUSH_KEYS = lambda J, th: [(0, (0, 0, 0)), (12, (0, 0, 0))]


COLS = "t roll pitch gx gy gz cLAP cRAP LAP RAP x y yaw FL FR lx ly rx ry sw quiet phase mv vx vy wz".split()
I = {k: i for i, k in enumerate(COLS)}


LATE = 0.                                        # share of late control steps (test_drive.py uses 6 %)


def run(a):
    dll, mod, scen, J, th, seed = a; rng = np.random.default_rng(seed); p = {**NOM, **MOD[mod], "tilt": 0.}; s = Sim(p, DEFAULT); m, d = s.m, s.d; pol = CPolicy(dll)
    for _ in range(300): s.step(DEFAULT)
    keys = KEYS if scen == "wsadqe" else PUSH_KEYS(J, th); T = keys[-1][0]; feet = [m.geom("l_foot").id, m.geom("r_foot").id]; v0 = d.qvel[:3].copy(); prev = DEFAULT.copy(); torso = m.body("base_link").id
    H, old, fell, hold = [], None, None, 0; goff, aoff = rng.normal(size=3) * .003, rng.normal(size=2) * .01; push = [(4., J, th)] if J else []
    if scen == "wsadqe": push = PUSH                 # light pushes while steering
    for i in range(int(T * 100)):
        t = i * .01; rot = d.xmat[torso].reshape(3, 3); acc = rot.T @ ((d.qvel[:3] - v0) / .01 + [0, 0, 9.81]); v0 = d.qvel[:3].copy(); g = rot.T[:, 2]; tl = s.tilt()
        lin = np.clip([acc[1] / 9.81 - g[1], -(acc[0] / 9.81 - g[0])], -1, 1); fz = [0, 0]
        for k in range(d.ncon):
            c = d.contact[k]; import mujoco; f = np.zeros(6); mujoco.mj_contactForce(m, d, k, f)
            for j, x in enumerate(feet):
                if x in (c.geom1, c.geom2) and 0 in (m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]): fz[j] += f[0] / 9.81
        x = np.r_[s.gyro + goff + rng.normal(size=3) * .003, acc + rng.normal(size=3) * .05, tl + .12 * lin + aoff, np.round(s.q / .00153) * .00153, np.abs(s.u[:11]) / 2.2 + .15, np.repeat(np.array(fz) * .65 / 4, 4), 0, 0]
        z = x if old is None else old; old = x                                                             # measurement from the previous DCM cycle
        if i % 2 == 0:
            goal = [c for tt, c in keys if tt <= t][-1]; rc, tgt = pol.step(z, goal)
            if rc: fell = t; break
            hold = hold - 1 if hold > 0 else int(rng.random() < LATE) if LATE else 0
            st, tg = prev.copy(), prev.copy() if hold else np.array(tgt); prev = tg; sub = 0; db = pol.debug()
        fx = np.zeros(2)
        for tp, Jp, thp in push:
            if tp <= t < tp + .1: yaw = np.arctan2(rot[1, 0], rot[0, 0]) + thp; fx = Jp / .1 * np.array([np.cos(yaw), np.sin(yaw)])
        d.xfrc_applied[m.body("torso").id, :2] = fx
        for _ in range(2): sub += 1; s.step(st + (tg - st) * sub / 4)
        fp = d.geom_xpos[feet]; H.append(np.r_[t, np.degrees(tl), np.degrees(s.gyro), np.degrees(tg[[4, 9]]), np.degrees(s.q[[4, 9]]), d.qpos[:2], np.arctan2(rot[1, 0], rot[0, 0]), fz, fp[0, :2], fp[1, :2], db, goal]); assert len(H[-1]) == len(COLS)
    return mod, scen, J, th, fell, np.array(H)


def rock(h, a, b):
    """Rocking: RMS of the pitch rate in the ~1-3 Hz band converted to deg (relative to 1.8 Hz)."""
    x = h[(h[:, 0] >= a) & (h[:, 0] < b)]
    return float(np.std(x[:, I['gy']]) / 11.3) if len(x) > 20 else float("nan")


def main():
    dll = sys.argv[1]; th = np.arange(4) * np.pi / 2; J = [(dll, m, "wsadqe", 0, 0, s) for m in MOD for s in range(2)] + [(dll, m, "push", j, a, 0) for m in MOD for j in (1., 2., 3., 4.) for a in th]
    with ProcessPoolExecutor(10) as ex: R_ = list(ex.map(run, J))
    print("WSADQE + light pushes (rocking = RMS [deg])")
    for m, sc, j, a, f, h in R_:
        if sc == "wsadqe":
            def v(a_, b_):                                       # mean forward speed in the robot frame
                x = h[(h[:, 0] > a_) & (h[:, 0] < b_)]
                if h[-1, 0] < b_: return np.nan
                dx, dy, y = np.diff(x[:, I["x"]]), np.diff(x[:, I["y"]]), x[:-1, I["yaw"]]; return float(np.sum(dx * np.cos(y) + dy * np.sin(y)) / (x[-1, 0] - x[0, 0]))
            def w(a_, b_):
                x = h[(h[:, 0] > a_) & (h[:, 0] < b_)]
                if h[-1, 0] < b_: return np.nan
                y = np.unwrap(x[:, I["yaw"]]); return float((y[-1] - y[0]) / (x[-1, 0] - x[0, 0]))
            print("  %-9s %-14s W %+.2f S %+.2f m/s  Q %+.2f E %+.2f rad/s | rocking: walk %.2f turn %.2f stop %.2f after push %.2f calm %.2f" % (m, "FALLS %.1f s" % f if f else "ok", v(4, 7), v(31, 33), w(10, 12), w(13, 15), rock(h, 4, 7), rock(h, 9, 15), rock(h, 15.8, 17), rock(h, 36, 37), rock(h, 38.5, 40)))
    print("Pushes while standing: falls / steps / time to calm down (< 0.1 deg)")
    for m in MOD:
        for jj in (1., 2., 3., 4.):
            r = [x for x in R_ if x[0] == m and x[1] == "push" and x[2] == jj]; steps, cal, mx = [], [], []
            for x in r:
                h = x[5]; mx.append(np.abs(h[h[:, 0] > 4][:, [I["roll"], I["pitch"]]]).max())
                if x[4]: continue
                air = np.minimum(h[:, I["FL"]], h[:, I["FR"]]) < .1; k = h[:, 0] > 4; steps.append(int(np.sum(np.diff(air[k].astype(int)) == 1))); e = [t for t in np.arange(4.2, 11.5, .1) if rock(h, t, t + .5) > .1]; cal.append((e[-1] + .5 if e else 4.2) - 4)
            print("  %-9s %.0f Ns: falls %d/4, max tilt %.0f deg, steps %s, calm after %s s" % (m, jj, sum(x[4] is not None for x in r), max(mx), steps, np.round(cal, 1).tolist()))
    if "--plot" in sys.argv:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as pl
        f, ax = pl.subplots(4, 1, figsize=(18, 14)); h = next(x[5] for x in R_ if x[0] == "resonance" and x[1] == "wsadqe")
        ax[0].plot(h[:, 0], h[:, I["pitch"]], label="pitch"); ax[0].plot(h[:, 0], h[:, I["roll"]], label="roll"); ax[0].plot(h[:, 0], h[:, I["sw"]] * 5, label="sw*5"); ax[1].plot(h[:, 0], h[:, I["cLAP"]], label="LAP command"); ax[1].plot(h[:, 0], h[:, I["LAP"]], label="LAP")
        ax[2].plot(h[:, 0], h[:, [I["FL"], I["FR"]]], label=["FzL kg", "FzR kg"]); h = next(x[5] for x in R_ if x[0] == "resonance" and x[2] == 2.); ax[3].plot(h[:, 0], h[:, I["pitch"]], label="2 Ns forward push: pitch"); ax[3].plot(h[:, 0], h[:, I["cLAP"]], label="LAP command")
        for a in ax: a.legend(); a.grid()
        pl.tight_layout(); pl.savefig(sys.argv[sys.argv.index("--plot") + 1], dpi=60)


if __name__ == "__main__": main()
