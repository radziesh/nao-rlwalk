"""PPO: asymmetric critic, L/R mirror loss, adaptive learning rate.

  python -m nao.ppo --run trial --iters 300 [--resume runs/x/model.pt] [--minutes 60]
"""
import argparse, json, time
import torch
import torch.nn as nn
from . import config as C
from .env import NaoEnv

HID = (384, 192, 96)


def mlp(i, h, o):
    L = []
    for k in h: L += [nn.Linear(i, k), nn.ELU()]; i = k
    return nn.Sequential(*L, nn.Linear(i, o))


class Norm(nn.Module):
    def __init__(self, n):
        super().__init__(); self.register_buffer("mean", torch.zeros(n)); self.register_buffer("var", torch.ones(n)); self.register_buffer("cnt", torch.tensor(1e-4))

    @torch.no_grad()
    def update(self, x):
        m, v, c = x.mean(0), x.var(0), x.shape[0]; d, t = m - self.mean, self.cnt + c
        self.var = (self.var * self.cnt + v * c + d * d * self.cnt * c / t) / t; self.mean = self.mean + d * c / t; self.cnt = torch.clamp(t, max=5e7)

    def forward(self, x): return ((x - self.mean) / (self.var.sqrt() + .02)).clamp(-8, 8)


class Agent(nn.Module):
    def __init__(self, crit_dim):
        super().__init__(); self.on, self.cn = Norm(C.OBS), Norm(crit_dim)
        self.trunk = mlp(C.OBS, HID[:-1], HID[-1]); self.act = nn.ELU(); self.head = nn.Linear(HID[-1], C.NA); self.aux = nn.Linear(HID[-1], 3)     # aux: torso velocity
        self.critic = mlp(crit_dim, (512, 256, 128), 1); self.logstd = nn.Parameter(torch.full((C.NA,), -.7))
        nn.init.orthogonal_(self.head.weight, .01); nn.init.zeros_(self.head.bias); self.sym, self.tab = False, None

    def feat(self, o): return self.act(self.trunk(self.on(o)))
    def pi(self, o):
        mu = self.head(self.feat(o))
        if not self.sym: return mu
        if self.tab is None or self.tab[0].device != o.device: self.tab = mirror_tables(o.device)
        oi, os_, ai, asg = self.tab                            # exactly left/right symmetric: the mean of the policy and of its mirror image
        return .5 * (mu + self.head(self.feat(o[..., oi] * os_))[..., ai] * asg)
    def v(self, c): return self.critic(self.cn(c)).squeeze(-1)


def mirror_tables(dev):
    """Permutation and signs of the mirror reflection of observations and actions."""
    ai, asg = torch.tensor(C.MIRROR_IDX), torch.tensor(C.MIRROR_SGN, dtype=torch.float); idx, sg = torch.arange(C.FRAME), torch.ones(C.FRAME)
    sg[[0, 2, 4, 6, C.ICMD + 1, C.ICMD + 2, C.ICLK, C.ICLK + 1]] = -1            # gyro x,z; acc y; AngleX; vy, wz; clock shifted by half a cycle
    for b in (C.IQ, C.IDQ, C.IACT): idx[b:b + 17] = b + ai; sg[b:b + 17] = asg
    idx[C.ICUR:C.ICT] = C.ICUR + ai[:11]; idx[C.ICT:C.IACT] = torch.tensor([C.ICT + 1, C.ICT, C.IBU + 1, C.IBU])
    return torch.cat([idx + k * C.FRAME for k in range(C.HIST)]).to(dev), sg.repeat(C.HIST).to(dev), ai.to(dev), asg.to(dev)


def main():
    ap = argparse.ArgumentParser(); A = ap.add_argument
    A("--run", default="trial"); A("--iters", type=int, default=300); A("--minutes", type=float, default=1e9); A("--envs", type=int, default=4096)
    A("--resume"); A("--seed", type=int, default=0); A("--push0", type=float, default=.15); A("--push_min", type=float, default=0.); A("--lr", type=float, default=1e-3); A("--smooth", type=float, default=1.); A("--calm", type=float, default=30.); A("--sym", action="store_true"); a_ = ap.parse_args()
    dev, T, gam, lam, N = "cuda:0", 24, .99, .95, a_.envs; out = C.ROOT / "runs" / a_.run; out.mkdir(parents=True, exist_ok=True)
    env = NaoEnv(N, seed=a_.seed); ag = Agent(env.critic_dim).to(dev); it0 = 0; env.push_scale = a_.push0; env.smooth = a_.smooth
    if a_.resume:
        ck = torch.load(a_.resume, map_location=dev, weights_only=True); ag.load_state_dict(ck["model"]); ag.sym = ck.get("sym", False); env.push_scale = max(ck["push"], a_.push_min); it0 = ck["it"] + 1
        if "level" in ck: env.level[:] = ck["level"].to(dev)[torch.randint(0, len(ck["level"]), (N,), device=dev)]
    opt = torch.optim.Adam(ag.parameters(), lr=a_.lr); lr = a_.lr
    if a_.resume:                                             # without the optimiser state the first step ruins the policy (KL > 3)
        if 'opt' in ck: opt.load_state_dict(ck['opt'])
        lr = ck.get('lr', 5e-5)
    if a_.sym: ag.sym = True
    oi, os_, ai, asg = mirror_tables(dev); z = lambda *s: torch.zeros(T, N, *s, device=dev)
    O, K, Ac, Mu, Vt = z(C.OBS), z(env.critic_dim), z(17), z(17), z(3); LP, Rw, Dn, V = z(), z(), z(), z(); vi = slice(C.FRAME, C.FRAME + 3)
    o, c = env.obs(), env._critic(env.hist[:, -1]); log = open(out / "log.jsonl", "a"); t0 = time.time(); ema = 0.
    for it in range(it0, it0 + a_.iters):
        ag.logstd.data.clamp_(-2.5, 0.); std = ag.logstd.detach().exp(); stat, falls = {}, 0.; env.pen = min(1., .2 + it / 600)
        with torch.no_grad():
            for t in range(T):
                if it < 2000: ag.on.update(o); ag.cn.update(c)
                mu = ag.pi(o); a = mu + std * torch.randn_like(mu); O[t], K[t], Ac[t], Mu[t], V[t], Vt[t] = o, c, a, mu, ag.v(c), c[:, vi]
                LP[t] = torch.distributions.Normal(mu, std).log_prob(a).sum(1); o, c, r, d, to = env.step(a)
                Rw[t] = r + gam * ag.v(env.term_crit) * to.float(); Dn[t] = d.float(); falls += (d & ~to).float().mean().item() / T
                for k, v in env.log.items(): stat[k] = stat.get(k, 0) + v.mean() / T
            nv = ag.v(c); adv = torch.zeros_like(Rw); g = 0
            for t in reversed(range(T)):
                g = Rw[t] + gam * (nv if t == T - 1 else V[t + 1]) * (1 - Dn[t]) - V[t] + gam * lam * (1 - Dn[t]) * g; adv[t] = g
            ret = adv + V
        bo, bk, ba, bm, bl, bv, br, badv, bvt = (x.reshape(T * N, *x.shape[2:]) for x in (O, K, Ac, Mu, LP, V, ret, adv, Vt)); badv = (badv - badv.mean()) / (badv.std() + 1e-8); kls, ms, sh = [], [], []
        for ep in range(4):
            for mb in torch.randperm(T * N, device=dev).chunk(4):
                ob = bo[mb]; f = ag.feat(ob); mu = ag.pi(ob) if ag.sym else ag.head(f); s = ag.logstd.exp(); dist = torch.distributions.Normal(mu, s); lp = dist.log_prob(ba[mb]).sum(1)
                with torch.no_grad(): kl = (torch.log(s / std) + (std ** 2 + (mu - bm[mb]) ** 2) / (2 * s ** 2) - .5).sum(1).mean().item()
                kls.append(kl); lr = max(1e-5, lr / 1.5) if kl > .02 else (min(1e-3, lr * 1.5) if 0 < kl < .005 else lr)
                for pg in opt.param_groups: pg["lr"] = lr
                ratio, ad = (lp - bl[mb]).exp(), badv[mb]; pl = -torch.min(ratio * ad, ratio.clamp(.8, 1.2) * ad).mean(); val = ag.v(bk[mb]); vc = bv[mb] + (val - bv[mb]).clamp(-.2, .2)
                vl = torch.max((val - br[mb]) ** 2, (vc - br[mb]) ** 2).mean(); sym = ((ag.pi(ob[:, oi] * os_) - (mu[:, ai] * asg).detach()) ** 2).mean(); aux = ((ag.aux(f) - bvt[mb]) ** 2).mean()
                # shaking: 2nd and 3rd time difference of the policy MEAN (no exploration noise), ankles 5x; natural 1 Hz gait motion costs almost nothing
                ei = torch.randint(0, N, (N // 8,), device=dev); ms_ = ag.pi(O[:, ei].reshape(-1, C.OBS)).reshape(T, len(ei), -1) * env.scale; ok = 1 - Dn[:, ei]
                e2 = ms_[2:] - 2 * ms_[1:-1] + ms_[:-2]; e3 = e2[1:] - e2[:-1]; k2 = ok[1:-1] * ok[:-2]; k3 = k2[1:] * k2[:-1]
                shake = ((e2 ** 2 * env.wr).sum(2) * k2).mean() + ((e3 ** 2 * env.wr).sum(2) * k3).mean(); pl = pl + a_.calm * shake; sh.append(shake.item())
                loss = pl + vl - .003 * dist.entropy().sum(1).mean() + sym + .2 * aux; opt.zero_grad(set_to_none=True); loss.backward(); nn.utils.clip_grad_norm_(ag.parameters(), 1.); opt.step(); ms.append(sym.item())
        ema = falls if it == it0 else .95 * ema + .05 * falls                                      # pushes grow while the robot rarely falls
        if ema < 1 / 1500 and float(stat['track']) > .6: env.push_scale = min(1.4, env.push_scale + .001)      # walking first, stronger pushes later (cap .8 until gap8; user: much stronger pushes)
        elif ema > 1 / 250: env.push_scale = max(.1, env.push_scale - .002)
        el = (time.time() - t0) / 60; last = it == it0 + a_.iters - 1 or el > a_.minutes
        if it % 10 == 0 or last:
            rec = dict(it=it, min=round(el, 1), rew=Rw.mean().item(), mttf_s=round(.02 / max(ema, 1e-6), 1), level=env.level.float().mean().item(), push=env.push_scale, std=std.mean().item(), lr=lr, kl=sum(kls) / len(kls), sym=sum(ms) / len(ms), shake=1e3 * sum(sh) / len(sh), aux=aux.item(), **{k: float(v) for k, v in stat.items()})
            log.write(json.dumps(rec) + "\n"); log.flush()
            if it % 50 == 0 or last: print({k: (round(v, 3) if isinstance(v, float) else v) for k, v in rec.items()}, flush=True)
        if it % 100 == 0 or last:
            ck = {"model": ag.state_dict(), "gait": [C.GAIT_HZ, C.GAIT_FWD, C.GAIT_SIDE], "ramp": C.RAMP, "sym": ag.sym, "it": it, "push": env.push_scale, "level": env.level.cpu(), "opt": opt.state_dict(), "lr": lr}; torch.save(ck, out / "model.pt")
            if it % 500 == 0: torch.save(ck, out / ("model_%d.pt" % it))
        if last: break


if __name__ == "__main__": main()
