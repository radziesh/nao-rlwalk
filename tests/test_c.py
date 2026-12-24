"""Does nao_policy.c compute the same as the training environment?   python tests/test_c.py runs/x/model.pt"""
import pathlib, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import numpy as np
import torch
from nao import config as C
from nao.env import NaoEnv
from nao.export import export, CPolicy
from nao.ppo import Agent

pt = sys.argv[1]; dll = export(pt, "parity"); p = CPolicy(dll)
import nao.config as C; _ck = torch.load(pt, map_location="cpu", weights_only=True)      # the gait of this policy, as the export writes it
C.GAIT_HZ, C.GAIT_FWD, C.GAIT_SIDE = _ck.get("gait", [1., 0., 0.]); C.RAMP = _ck.get("ramp", 1e-3)
e = NaoEnv(16, dr=False, push=True, terrain=False); e.max_len = 10 ** 6; e.push_scale = .25; e.pmul[:] = 1
ag = Agent(e.critic_dim).to(e.dev); ck = torch.load(pt, map_location=e.dev, weights_only=True); ag.load_state_dict(ck["model"]); ag.sym = ck.get("sym", False)
e.fixed_cmd = torch.zeros(3, device=e.dev); e.reset(torch.ones(16, dtype=torch.bool, device=e.dev)); e.quiet[:] = 0; e.phase[:] = 0
# the environment starts like the C code: previous action 0, base pose Q0
for x in (e.a1, e.a2): x[:] = 0
for x in (e.tf, e.base, e.t1, e.dcm): x[:] = e.q0
keep = {}; org = e._frame
def spy(sens, q, tau, q4, act, fp, R):
    keep["ang0"] = e.ang_f.clone(); f = org(sens, q, tau, q4, act, fp, R); g = f[:, :2] / C.S_GYRO; a = C.CTRL_DT / .5
    pr = keep["ang0"] + g * C.CTRL_DT; keep["plate"] = (e.ang_f - pr * (1 - a)) / a; return f
e._frame = spy; mx = 0; k = 0; w = -1; D, T, SW, ESW = [], [], [], []
with torch.no_grad():
    f0 = e.hist[:, -1].clone(); f0[:, C.IACT:C.ICMD] = 0; f0[:, C.IDQ:C.ICUR] = 0; f0[:, C.ICMD:] = 0; e.hist[:] = f0[:, None]; e.ang_f[:] = 0; plate = torch.zeros(16, 2, device=e.dev)
    for i in range(1500):
        if i % 150 == 0: e.fixed_cmd = torch.tensor([[0, 0, 0], [.3, 0, 0], [0, 0, 0], [0, 0, .6], [.2, 0, -.6], [0, 0, 0], [0, .07, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]][i // 150], device=e.dev, dtype=torch.float); e.goal[:] = e.fixed_cmd
        f = e.hist[0, -1].cpu().numpy(); raw = np.zeros(46, np.float32); raw[:3] = f[:3] / C.S_GYRO; raw[3:6] = f[3:6] * 9.81; raw[6:8] = plate[0].cpu().numpy(); raw[8:25] = f[8:25] + C.DEFAULT; raw[25:36] = f[42:53] / C.S_CUR
        raw[36:40] = f[53]; raw[40:44] = f[54]; raw[44:46] = f[55:57]; rc, t = p.step(raw, e.goal[0].cpu().numpy()); e.step(ag.pi(e.obs())); plate = keep["plate"]
        if rc or bool(e.fell[0]): print("fall at step", i, "rc", rc); break
        dlt = np.abs(t - e.t1[0].cpu().numpy()).max(); k = i
        assert np.isfinite(dlt), 'NaN at step %d' % i
        D.append(dlt); T.append(t.copy()); SW.append(p.debug()[0]); ESW.append(float(e.sw[0]))
        if dlt > mx: mx = dlt; w = i
        e.ep[:] = i + 5 if i else 5
print("steps %d, max command difference %.5f rad (step %d)" % (k + 1, mx, w))
D, T, SW, ESW = map(np.array, (D, T, SW, ESW))
print("difference: median %.2e, 99%% %.2e, max %.2e | spread of C commands (std, max over joints) %.4f rad | sw C max %.2f, env max %.2f, max sw difference %.3f" % (np.median(D), np.percentile(D, 99), D.max(), T.std(0).max(), SW.max(), ESW.max(), np.abs(SW - ESW).max()))
assert k == 1499, "the test did not reach the end"
assert T.std(0).max() > .01, "the commands do not change - the test checks nothing"
assert mx < 2e-3
