"""How natural the gait is: a policy against the previous project's one in its ideal simulation (no ankle lag).
  python tests/gait.py build/a/policy.dll [...] [--key W] [--film DIR]
Prints wobble by frequency (what one gait cycle needs is 1-3 Hz, everything above is shaking), step size, foot height, landing speed; --film saves pictures of one gait cycle.
  --var full,full-i,...   only these variants
Variants: ideal (previous project's assumptions, no lag), full / resonance (measured robot), naoqi (full + 25 ms, as in the *_naoqi worlds)."""
import ctypes as ct, json, pathlib, sys
from concurrent.futures import ProcessPoolExecutor
R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "tests")]
import mujoco, numpy as np
from nao.config import ACT, DEFAULT
from nao.export import CPolicy
from nao.robot_sim import NOM, Sim
from nao.scenario import velocity

L = lambda f: json.loads((R / "nao" / f).read_text()); FULL = L("drive.json")
VAR = {"ideal": dict(kp=52, kd=1.2, d=.0, tf=.001, fric=.05, mu=0, arm=.01, kflex=500, cflex=1, tilt=0, fst=0, ki=0, tsat=8, kp_h=1, kflex_h=600, kp_r=1.15, kd_r=1.3),
       "full": FULL, "resonance": L("drive_resonance.json"), "shaky": L("drive_shaky.json"), "naoqi": {**FULL, "d": FULL["d"] + .025}}
BANDS = ((.5, 1.5), (1.5, 2.5), (2.5, 3.5), (3.5, 6), (6, 10), (10, 20))


class Old:
    """C++ core of the previous project (read only): build/rlwalk_core_vNN.dll."""
    def __init__(self, v):
        self.L = ct.CDLL(str(R.parent / f"nao_rl/build/rlwalk_core_{v}.dll")); self.L.t_new(); self.L.t_prep(); self.L.t_begin(0); self.q, self.ms, self.st = (ct.c_float * 17)(), ct.c_int(), ct.c_int()
    def __call__(self, i, x, c):
        self.L.t_cmd((ct.c_float * 3)(*c)); z = np.r_[x, 0, 0, 0, 0, 0].astype(np.float32)[:51]
        return np.array(self.q) if self.L.t_tick(z.ctypes.data_as(ct.POINTER(ct.c_float)), ct.c_int(1000 + 10 * i), self.q, ct.byref(self.ms), ct.byref(self.st)) and self.ms.value <= 40 else None


class New:
    def __init__(self, dll): self.p = CPolicy(dll)
    def __call__(self, i, x, c): return self.p.step(x[:46], c)[1] if i % 2 == 0 else None


# Suffix of a variant: sensors as in the simulated NAOqi: "i" no motor currents, "z" no yaw gyro, "l" 7 % late steps, e.g. full-iz


def run(a, film=None):
    who, var, key, T = a; s = Sim({**NOM, **VAR[var.split("-")[0]], "tilt": 0.}, DEFAULT); m, d = s.m, s.d; pol = Old(who) if who.startswith("v") else New(who); rng = np.random.default_rng(0)
    for _ in range(300): s.step(DEFAULT)
    feet = [m.geom("l_foot").id, m.geom("r_foot").id]; b = m.body("base_link").id; v0 = d.qvel[:3].copy(); old = None; A = B = DEFAULT.copy(); sub = 4; H = []; pics = []
    if film: ren = mujoco.Renderer(m, 300, 230); cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 1.0, -8, 90
    for i in range(int(T * 100)):
        t = i * .01; rot = d.xmat[b].reshape(3, 3); acc = rot.T @ ((d.qvel[:3] - v0) / .01 + [0, 0, 9.81]); v0 = d.qvel[:3].copy(); fz = np.zeros(2); f = np.zeros(6)
        for k in range(d.ncon):
            for j, g in enumerate(feet):
                if g in (d.contact[k].geom1, d.contact[k].geom2): mujoco.mj_contactForce(m, d, k, f); fz[j] += f[0] / 9.81
        x = np.r_[s.gyro + rng.normal(size=3) * .003, acc + rng.normal(size=3) * .05, s.tilt(), np.round(s.q / .00153) * .00153, np.abs(s.u[:11]) / 2.2, np.repeat(fz * .8 / 4, 4), 0, 0]
        flt = var.split("-")[1] if "-" in var else ""
        if "i" in flt: x[25:36] = 0
        if "z" in flt: x[2] = 0
        z = x if old is None else old; old = x; q = pol(i, z, velocity(key) if t > 4 else [0, 0, 0])
        if q is not None and "l" in flt and rng.random() < .07: q = B
        if q is not None: A = A + (B - A) * min(1, sub / 4); B = q; sub = 0
        H.append(np.r_[t, np.degrees(s.gyro), np.degrees(s.tilt()), np.degrees(s.q), np.degrees(B), d.qpos[:3], fz, d.geom_xpos[feet].ravel(), np.arctan2(rot[1, 0], rot[0, 0])])
        if film and t >= film[0] and len(pics) < film[1] and i % film[2] == 0: cam.lookat[:] = [d.qpos[0], d.qpos[1], .27]; ren.update_scene(d, cam); pics.append(ren.render().copy())
        for _ in range(2): sub += 1; s.step(A + (B - A) * min(1, sub / 4))
        if np.abs(s.tilt()).max() > .8: break
    return a, np.array(H), pics


def bands(x, fs=100):
    x = x - x.mean(); w = np.hanning(len(x)); F = np.abs(np.fft.rfft(x * w)) ** 2; f = np.fft.rfftfreq(len(x), 1 / fs); k = np.sum(w ** 2) * len(x) / 2
    return np.array([np.sqrt(F[(f >= a) & (f < b)].sum() / k) for a, b in BANDS])


def report(a, H):
    who, var, key, T = a; w = H[H[:, 0] > 6]; name = f"{pathlib.Path(who).parent.name if '/' in who else 'previous ' + who:14s} {var:9s} {key}"
    if H[-1, 0] < T - .05: print(f"{name}: FALLS at {H[-1, 0]:.1f} s"); return
    I = 6; J = I + 17; P = J + 17; q = w[:, I:J]; c = w[:, J:P]; fz = w[:, P + 3:P + 5]; ft = w[:, P + 5:P + 11].reshape(-1, 2, 3); s = lambda x: " ".join("%5.1f" % v for v in bands(x)); s2 = lambda x: " ".join("%5.2f" % v for v in bands(x))
    con = fz > .3; land = [(np.diff(con[:, j].astype(int)) == 1).nonzero()[0] for j in range(2)]; vz = np.diff(ft[..., 2], axis=0) * 100; v = [vz[max(0, k - 2):k + 1, j].min() for j in range(2) for k in land[j]]
    n = sum(map(len, land)) / 2 / (w[-1, 0] - w[0, 0]); d = np.linalg.norm(w[-1, P:P + 2] - w[0, P:P + 2]) / (w[-1, 0] - w[0, 0])
    print(f"{name}: speed {d:.2f} m/s, contacts per foot {n:.2f}/s, foot lift {1000 * (np.percentile(ft[..., 2], 98) - np.percentile(ft[..., 2], 5)):.0f} mm, landing {-np.mean(v) if v else 0:.2f} m/s, peak foot load {np.percentile(fz, 99):.1f} kg, both feet {100 * con.all(1).mean():.0f}%")
    print("   bands          0.5-1.5 -2.5  -3.5    -6   -10   -20 Hz"); print("   pitch rate dps ", s(w[:, 2])); print("   roll rate dps  ", s(w[:, 1])); print("   yaw rate dps   ", s(w[:, 3]))
    for j in ("LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll", "LHipRoll"): k = ACT.index(j); print(f"   {j:12s} joint {s2(q[:, k])} | command {s2(c[:, k])}")


def main():
    a = sys.argv[1:]; key, film = "W", None
    if "--key" in a: i = a.index("--key"); key = a[i + 1]; del a[i:i + 2]
    if "--film" in a: i = a.index("--film"); film = pathlib.Path(a[i + 1]); del a[i:i + 2]
    V = list(VAR)
    if "--var" in a: i = a.index("--var"); V = a[i + 1].split(","); del a[i:i + 2]
    J = [(v, "ideal", key, 18.) for v in ("v19", "v27")] + [(p, m, key, 18.) for p in a for m in V]
    with ProcessPoolExecutor(10) as ex: res = list(ex.map(run, J))
    for q, h, _ in res: report(q, h)
    if film:
        from PIL import Image
        film.mkdir(parents=True, exist_ok=True)
        for q in J:
            p = run((*q[:3], 9.5), (8., 24, 4))[2]
            if p: Image.fromarray(np.vstack([np.hstack(p[k:k + 12]) for k in range(0, len(p) // 12 * 12, 12)])).save(film / f"{pathlib.Path(q[0]).parent.name if '/' in q[0] else q[0]}_{q[1]}.png")


if __name__ == "__main__": main()
