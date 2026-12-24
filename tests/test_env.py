"""Agreement of the GPU environment with the reference simulation + speed.   python tests/test_env.py"""
import json, pathlib, sys, time
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import numpy as np
import torch
from nao import config as C
from nao.env import NaoEnv
from nao.robot_sim import Sim, NOM


def step_test():
    """2 deg ankle step: the same response as the simulation fitted to the robot."""
    e = NaoEnv(16, dr=False, push=False, terrain=False); e.fixed_cmd = torch.zeros(3, device=e.dev); e.max_len = 10 ** 6
    e.reset(torch.ones(16, dtype=torch.bool, device=e.dev))
    s = Sim({**NOM, **json.loads((C.ROOT / "nao/drive.json").read_text()), "tilt": 0}, C.DEFAULT); prev = C.DEFAULT.copy(); H, K = [], []
    for i in range(400):
        a = torch.zeros(16, 17, device=e.dev); t = C.DEFAULT.copy()
        if i >= 200: a[:, [4, 9]] = float(np.radians(2) / .35); t[[4, 9]] += np.radians(2)
        e.sw[:] = 0; e.quiet[:] = 0; e.step(a); H.append(float(e.qvel[:, 4].median()) * 57.3)
        for k in range(4): s.step(prev + (t - prev) * (k + 1) / 4)
        prev = t; K.append(s.gyro[1] * 57.3)
    H, K = np.array(H)[200:], np.array(K)[200:]
    print("2 deg ankle step, gy [deg/s] every 60 ms\n  GPU ", H[:42:3].round(0), "\n  ref.", K[:42:3].round(0))
    r = np.corrcoef(H[:60], K[:60])[0, 1]; print("correlation %.3f, max %.0f / %.0f" % (r, abs(H).max(), abs(K).max())); assert r > .85


def speed(n=4096):
    e = NaoEnv(n); a = torch.zeros(n, 17, device=e.dev); torch.cuda.synchronize(); t = time.time(); f, L = 0, {}
    for _ in range(100):
        o, c, r, d, to = e.step(a + .2 * torch.randn_like(a)); f += e.fell.float().mean().item()
        for k, v in e.log.items(): L[k] = L.get(k, 0) + v.mean().item() / 100
    torch.cuda.synchronize(); free, tot = torch.cuda.mem_get_info()
    print("%.0f k steps/s, obs %s critic %d, falls/step %.4f, nan %s, VRAM %.1f GB" % (n * .1 / (time.time() - t), tuple(o.shape), c.shape[1], f / 100, bool(torch.isnan(o).any() | torch.isnan(r).any()), (tot - free) / 1e9))
    z = e.qpos[:, 2] - e.sxpos[:, e.sole, 2].amin(1); print("terrain levels", e.level.float().mean().item(), "torso height above the foot", z.median().item(), "| foot above terrain, median", (e.sxpos[:, e.sole, 2] - e.height(e.sxpos[:, e.sole, 0], e.sxpos[:, e.sole, 1])).median().item())
    print({k: round(v, 3) for k, v in L.items()})


if __name__ == "__main__": step_test(); speed()
