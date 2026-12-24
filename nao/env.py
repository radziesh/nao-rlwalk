"""Parallel NAO V5 environment (mujoco-warp + torch) with the measured drive chain (robot_sim.py, drive*.json)."""
import json
import math
import numpy as np
import torch
import warp as wp
import mujoco_warp as mjw
from . import config as C, terrain as T, train_model as TM
from .robot_sim import NOM, SOLE, HIPFLEX

G = 9.81
# Reference compliance to a push (as in Kikuuwe's videos): lean'' = K F - 2 W lean' - W^2 lean
COMP_K, COMP_W, COMP_MAX = 1.27, 4.0, .42
POS = ("lin", "prog", "ang", "alive", "phase", "clear", "lift", "arms", "comply", "posture")
PI2 = 2 * math.pi


@wp.kernel
def tangent_planes(H: wp.array2d(dtype=float), hx: float, hy: float, cell: float, pt: wp.array(dtype=int), pl: wp.array(dtype=int),
                   gx: wp.array2d(dtype=wp.vec3), gq: wp.array2d(dtype=wp.quat)):
    w, k = wp.tid()
    p = gx[w, pt[k]]
    u = wp.clamp((p[0] + hx) / cell, 0.0, float(H.shape[1]) - 1.01)
    v = wp.clamp((p[1] + hy) / cell, 0.0, float(H.shape[0]) - 1.01)
    i = int(u); j = int(v)
    a = u - float(i); b = v - float(j)
    h00 = H[j, i]; h01 = H[j, i + 1]; h10 = H[j + 1, i]; h11 = H[j + 1, i + 1]
    dx = ((h01 - h00) * (1.0 - b) + (h11 - h10) * b) / cell
    dy = ((h10 - h00) * (1.0 - a) + (h11 - h01) * a) / cell
    n = wp.normalize(wp.vec3(-dx, -dy, 1.0))
    q = wp.normalize(wp.vec4(1.0 + n[2], -n[1], n[0], 0.0))
    gx[w, pl[k]] = wp.vec3(p[0], p[1], (h00 * (1.0 - a) + h01 * a) * (1.0 - b) + (h10 * (1.0 - a) + h11 * a) * b)
    gq[w, pl[k]] = wp.quat(q[0], q[1], q[2], q[3])


IB = 8                                 # IMU history, 10 ms per entry (age up to 70 ms)


def rot_inv(q, v):
    w, u = q[:, :1], -q[:, 1:]
    t = 2 * torch.cross(u, v, dim=1)
    return v + w * t + torch.cross(u, t, dim=1)


def quat_mat(q):
    w, x, y, z = q.unbind(-1)
    return torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).reshape(*q.shape[:-1], 3, 3)


def symmetrize(t):
    """L/R mirror mean; HipYawPitch spreads the legs slightly (45 deg axis -> HipPitch correction). Identical in C."""
    idx = torch.as_tensor(C.MIRROR_IDX, device=t.device); sg = torch.as_tensor(C.MIRROR_SGN, device=t.device, dtype=t.dtype)
    o = .5 * (t + t[:, idx] * sg); d = C.HYP_STAND - o[:, 0]; o[:, 0] = C.HYP_STAND; o[:, [2, 7]] -= .7071 * d[:, None]
    o[:, 5] = -o[:, 1] + .01; o[:, 10] = -o[:, 6] - .01      # soles flat
    return o


def yaw_of(q):
    return torch.atan2(2 * (q[:, 0] * q[:, 3] + q[:, 1] * q[:, 2]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))


_AP = (-1.189442, -.840027, -.700051, -.449946, .100007, .349938, .922755)
_ALO = (-.049916, -.179943, -.397935, -.397935, -.397935, -.397935, 0.)
_AHI = (.075049, .169995, .220086, .768992, .768992, .550477, .049916)


def limits(t, lo, hi):
    """Ranges, limbs not pressing on each other, AnkleRoll(AnklePitch) - identical in C on the robot."""
    t = torch.minimum(torch.maximum(t, lo), hi).clone()
    d = (C.LEG_GAP - (t[:, 1] - t[:, 6])).clamp(0); t[:, 1] += .5 * d; t[:, 6] -= .5 * d
    t[:, 12] = torch.maximum(t[:, 12], C.ARM_GAP + t[:, 1].clamp(min=0))
    t[:, 15] = torch.minimum(t[:, 15], -C.ARM_GAP + t[:, 6].clamp(max=0))
    P, L, H = (torch.tensor(x, device=t.device) for x in (_AP, _ALO, _AHI))
    for ip, ir, sg in ((4, 5, 1.), (9, 10, -1.)):
        p = t[:, ip].clamp(P[0], P[-1]); i = (torch.searchsorted(P, p.contiguous()) - 1).clamp(0, 5); f = (p - P[i]) / (P[i + 1] - P[i])
        t[:, ir] = sg * torch.minimum(torch.maximum(sg * t[:, ir], L[i] + f * (L[i + 1] - L[i])), H[i] + f * (H[i + 1] - H[i]))
    return t


def feet_off(q):
    x = lambda h, k: .1 * torch.sin(h) + .1029 * torch.sin(h + k)
    return ((x(q[:, 2], q[:, 3]) - x(q[:, 7], q[:, 8])).abs() > .02) | ((q[:, 1] - q[:, 6]).abs() > .10)


class NaoEnv:
    def __init__(self, n=4096, seed=0, dev="cuda:0", dr=True, push=True, ep_s=20., terrain=True):
        self.n, self.dev, self.dr, self.push = n, dev, dr, push
        wp.config.quiet = True; wp.init(); torch.manual_seed(seed)
        H, org, self.hx, self.hy = T.make(seed)
        self.H, self.org = torch.tensor(H, device=dev), torch.tensor(org, device=dev)
        mj = self.mj = TM.build()
        F = ["pair_friction", "pair_solref", "body_mass", "body_inertia", "body_ipos", "body_subtreemass", "body_invweight0",
             "dof_invweight0", "dof_armature", "dof_frictionloss", "dof_damping", "jnt_stiffness"]
        self.m = mjw.put_model(mj, batch_sizes={f: n for f in F})
        self.m.opt.warn_overflow &= ~(mjw.OverflowType.ITERATIONS | mjw.OverflowType.LS_ITERATIONS)
        d = self.d = mjw.make_data(mj, nworld=n, naconmax=n * 24, njmax=120); t = wp.to_torch
        self.qpos, self.qvel, self.ctrl, self.ws = t(d.qpos), t(d.qvel), t(d.ctrl), t(d.qacc_warmstart)
        self.xfrc, self.sens, self.sxpos, self.sxq = t(d.xfrc_applied), t(d.sensordata), t(d.site_xpos), t(d.site_xquat)
        self.nacon, self.cgeom, self.cdist, self.cworld = t(d.nacon), t(d.contact.geom), t(d.contact.dist), t(d.contact.worldid)
        self.fl = t(self.m.dof_frictionloss)
        ten = lambda a: torch.tensor(np.asarray(a), device=dev, dtype=torch.float)
        J = [mj.joint(C.joint_of(a)) for a in C.ACT]
        self.qi = torch.tensor([int(j.qposadr[0]) for j in J], device=dev); self.di = torch.tensor([int(j.dofadr[0]) for j in J], device=dev)
        r = mj.joint("RHipYawPitch"); self.rh = (int(r.qposadr[0]), int(r.dofadr[0])); self.legd = self.di[:11]
        self.sole = [mj.site("L_sole").id, mj.site("R_sole").id]; self.tb = mj.body("torso").id      # pushes at the torso centre of mass (base_link is massless, with an offset application point)
        self.is_own = torch.tensor([mj.geom_contype[i] == 4 for i in range(mj.ngeom)], device=dev)
        self.q0, self.scale, self.lo, self.hi = ten(C.DEFAULT), ten(C.ACTION_SCALE), ten(C.LO), ten(C.HI)
        self.qs = limits(ten(C.STAND)[None], self.lo, self.hi)[0]; self.qr = limits(self.q0[None], self.lo, self.hi)[0]
        self.tmax = ten([C.motor(a)[0] for a in C.ACT]); self.roll = ten(["Roll" in a or "Yaw" in a for a in C.ACT])[None]
        self.s_cmd, self.c_lo, self.c_hi, self.slew = ten(C.S_CMD), ten(C.CMD_LO), ten(C.CMD_HI), ten(C.CMD_SLEW)
        self.wr = torch.ones(17, device=dev); self.wr[C.ANKLES] = 5.; self.wr[11:] = .15       # jerky ankles cost 5x
        self._randomize()

        ids = lambda x: wp.array(x, dtype=int, device=dev)
        pts = ids([mj.geom("%s_pt%d" % (s, k)).id for s in "lr" for k in range(TM.NPT)]); pls = ids([mj.geom("tan%d" % k).id for k in range(2 * TM.NPT)])
        Hw = wp.array(H, dtype=float, device=dev)
        with wp.ScopedCapture(dev) as c:
            wp.launch(tangent_planes, dim=(n, 2 * TM.NPT), device=dev, inputs=[Hw, self.hx, self.hy, T.CELL, pts, pls, d.geom_xpos, d.geom_xquat])
            mjw.step(self.m, d)
        self.g_step = c.graph
        with wp.ScopedCapture(dev) as c: mjw.kinematics(self.m, d)
        self.g_kin = c.graph

        z = lambda *s: torch.zeros(n, *s, device=dev); b = lambda *s: torch.zeros(n, *s, dtype=torch.bool, device=dev); L = lambda: z().long()
        self.max_len = int(ep_s / C.CTRL_DT); self.ep = torch.randint(0, self.max_len, (n,), device=dev)
        self.level = torch.randint(0, 3, (n,), device=dev); self.type = torch.arange(n, device=dev) % len(T.TYPES)
        self.fixed_level = None if terrain else 0
        if not terrain: self.type[:] = 0
        self.start, self.cmd, self.goal, self.phase, self.cmd_t = z(2), z(3), z(3), z(), L()
        self.a1, self.a2, self.t1, self.dcm, self.u, self.I, self.qm, self.qdp, self.tf, self.base = (z(17) for _ in range(10))
        self.buf, self.hist = z(28, 17), z(C.HIST, C.FRAME)
        self.rollf = z(); self.yawi = z(); self.lsh = z(); self.ang_f, self.vf, self.wlp, self.wf, self.fprev, self.air, self.vzp, self.ct = z(2), z(2), z(2), z(), z(2, 3), z(2), z(2), b(2); self.cref = z(2)   # cref: speed the gait is judged against
        self.sw, self.quiet, self.moved, self.stopping, self.wprev, self.mprev = z(), L(), b(), b(), b(), b(); self.wt = z()      # wt: control steps since walking started
        self.pt, self.pwait, self.pf, self.since = L(), L(), z(6), L()
        self.hold = torch.zeros(n, dtype=torch.long, device=dev); self.late = .06 * torch.rand(n, device=dev)
        self.driver = torch.rand(n, device=dev) < .35                                    # share of robots steered like through a maze
        self.pmul = torch.rand(n, device=dev).clamp(min=.25) * (torch.rand(n, device=dev) > .2).float()
        self.lean, self.dlean, self.flp, self.strong, self.anchor = z(2), z(2), z(2), z(), z(2, 2); self.plant = z(2, 2)      # plant: where each foot last stood
        self.ib, self.past, self.push_scale, self.pen, self.fixed_cmd, self.log, self.fell = None, None, .3, 1., None, {}, b()
        self.smooth = 1.
        self.reset(torch.ones(n, dtype=torch.bool, device=dev))
        self.ep[:] = torch.randint(0, self.max_len, (n,), device=dev)
        self.critic_dim = self._critic(self.hist[:, -1]).shape[1]

    # ---------------------------------------------------------------- randomised robot
    def _randomize(self):
        n, dev, r, m, t = self.n, self.dev, float(self.dr), self.m, wp.to_torch
        u = lambda a, b, *s: torch.rand(n, *s, device=dev) * (b - a) + a
        jit = lambda x, *s: torch.exp(r * u(-math.log(x), math.log(x), *s))
        P = [{**NOM, **json.loads((C.ROOT / "nao" / f).read_text())} for f in ("drive.json", "drive_resonance.json", "drive_shaky.json")]
        # robot between the measured drive and either the resonance variant or the 'shaky' one: fitted to the real robot's torso shaking
        # while walking (robot_data/rlwalk_log_real_robot_4.csv: 3-12 Hz gyro 3-4x the simulation) - ~70 ms command lag, weak damping, soft sole. A joint fit to three policies (drive_shaky_fit3.json) made training worse: runs/shaky3-4
        sh = (u(0, 1) < .65) if self.dr else torch.zeros(n, dtype=torch.bool, device=dev)
        w = torch.where(sh, u(.4, 1.3), u(0, 1)) if self.dr else torch.zeros(n, device=dev)        # shaky side reaches 30 % beyond the fitted robot: margin
        # 65 % shaky, mostly near the fitted robot (was 45 %, 0-1.3): push4 survived 2.5 Ns from behind on the measured drive but not on the
        # shaky one, and Webots (shaky) fell at 2.5 Ns
        mix = lambda k: torch.exp((1 - w) * math.log(max(P[0][k], 1e-4)) + w * torch.where(sh, math.log(max(P[2][k], 1e-4)), math.log(max(P[1][k], 1e-4))))
        rl = self.roll; mr = lambda k, kr: mix(k)[:, None] * (1 - rl + rl * mix(kr)[:, None])
        self.kp = mr("kp", "kp_r") * jit(1.25, 1) * jit(1.12, 17); self.kp[:, [2, 7]] *= mix("kp_h")[:, None]; self.kp[:, 11:] = 14.4 * jit(1.8, 1)      # arms 8-26: on the robot they run at stiffness 0.4 (was 0.8, kp ~20) so a person can take the robot by the arm
        kd = mr("kd", "kd_r") * jit(1.5, 1) * jit(1.15, 17); kd[:, 11:] = .8 * jit(1.4, 1)
        self.ki = mix("ki")[:, None] * jit(1.6, 1)
        self.ts = torch.minimum(mix("tsat")[:, None] * (1 + .54 * rl) * jit(1.25, 1), self.tmax); self.ts[:, 11:] = self.tmax[11:] * .6
        self.dly = ((mix("d") + r * u(-.008, .012)).clamp(0, .085) / C.PHYS_DT).round().long()
        self.al = (C.PHYS_DT / (mix("tf") + r * u(0, .012)).clamp(min=.001)).clamp(max=1.)[:, None]
        self.fr, self.mu = mix("fric")[:, None] * jit(2., 1) * jit(1.4, 11), mix("mu")[:, None] * jit(1.5, 1)
        self.fst, self.vs = mix("fst")[:, None] * jit(2.2, 1) * jit(1.4, 11), mix("vs")[:, None] * jit(1.3, 1)
        dmp, arm, st = t(m.dof_damping), t(m.dof_armature), t(m.jnt_stiffness)
        dmp[:, self.di] = kd; dmp[:, self.rh[1]] = .05; arm[:, self.legd] = mix("arm")[:, None] * jit(1.3, 1); arm[:, self.rh[1]] = .002; self.fl[:, self.rh[1]] = 1e-3
        for js, k in ((SOLE, "kflex"), (HIPFLEX, "kflex_h")):
            for j in js:
                q = self.mj.joint(j); st[:, q.id] = (mix(k) * jit(1.3) * (mix("kflex_r") if "Roll" in j else 1.)).clamp(max=400.); arm[:, int(q.dofadr[0])] = .006;      # stability with a 5 ms step
                dmp[:, int(q.dofadr[0])] = mix("cflex") * jit(1.5)
        self.carpet = u(0, 1) < .3 * r
        self.fric = torch.where(self.carpet, u(.6, 1.3), u(.4, 1.1)) if r else torch.full((n,), .8, device=dev)
        self.soft = torch.where(self.carpet, u(.03, .13), u(.011, .02)) if r else torch.full((n,), .029, device=dev)      # carpet up to .13: the real one is softer than .09
        t(m.pair_friction)[:, :, :2] = self.fric[:, None, None]; t(m.pair_solref)[..., 0] = self.soft[:, None]
        ms, inr, ip = t(m.body_mass), t(m.body_inertia), t(m.body_ipos); s = 1 + r * u(-.08, .08, self.mj.nbody); ms *= s; inr *= s[..., None]
        tb = self.mj.body("torso").id; self.dm = r * u(-.15, .35); ms[:, tb] += self.dm
        self.dcom = r * u(-1, 1, 3) * torch.tensor([.02, .015, .012], device=dev)      # forward up to 2 cm (was 1.2): Webots stands with the ankles 1.6 deg more forward      # sideways up to 1.5 cm (was 0.8): the real robot favours one leg (rlwalk_log_gap6: right leg lifts less on Q, D barely moves); ip[:, tb] += self.dcom
        mjw.set_const(m, self.d)
        # sensors
        self.qoff = r * u(-.02, .02, 17); self.qoff[:, [1, 5, 6, 10]] *= 1.75;      # hip/ankle roll offsets up to 2 deg (measured ankle offset ~2 deg)
        self.gb, self.ab, self.angb = r * u(-.01, .01, 3), r * u(-.35, .35, 3), r * u(-.022, .022, 2)
        self.acc_err = u(.05, .2, 1) if r else torch.full((n, 1), .12, device=dev)      # the IMU board's Angle mixes in acceleration (measured: 1.4x when standing)
        self.cg, self.co = jit(1.4, 11), r * u(0, .4, 11); self.cok = 1. - r * (torch.rand(n, 1, device=dev) < .3).float()      # 30% without current readings: the gait must not depend on them
        self.fg = u(.55, 1.05, 2) if r else torch.ones(n, 2, device=dev); self.bump = (u(0, 1, 2) > .1 * r).float()
        self.lat = torch.multinomial(torch.tensor([.35, .4, .25], device=dev), n, replacement=True) if r else torch.ones(n, dtype=torch.long, device=dev)   # measurement age 0/10/20 ms
        # the IMU (gyro, acc, board angle) arrives later than the encoders: about 40 ms on the robot (real logs, gyro vs stance-leg kinematics); +0..50 ms here
        self.ilat = torch.multinomial(torch.tensor([.1, .12, .18, .22, .22, .16], device=dev), n, replacement=True) if r else torch.full((n,), 3, dtype=torch.long, device=dev)

    def height(self, x, y):
        H = self.H
        u = ((x + self.hx) / T.CELL).clamp(0, H.shape[1] - 1.01); v = ((y + self.hy) / T.CELL).clamp(0, H.shape[0] - 1.01)
        i, j = u.long(), v.long(); a, b = u - i, v - j
        return (H[j, i] * (1 - a) + H[j, i + 1] * a) * (1 - b) + (H[j + 1, i] * (1 - a) + H[j + 1, i + 1] * a) * b

    def _new_cmd(self, i):
        k = len(i)
        if not k: return
        r = torch.rand(k, 6, device=self.dev); c = self.c_lo + (self.c_hi - self.c_lo) * r[:, :3]; md = r[:, 3]
        c[md < .35, 1:] = 0; c[(md >= .35) & (md < .5), :2] = 0; c[md > .72] = 0
        key = r[:, 4] < .5                                                              # WSADQE keyboard: full values, short, sudden
        K = torch.tensor([[1, 0, 0], [1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [0, 0, 1], [0, 0, -1],
                          [1, 0, 1], [1, 0, -1], [0, 1, 1], [0, 1, -1], [0, -1, 1], [0, -1, -1], [0, 1, 1], [0, 1, -1], [0, -1, 1], [0, -1, -1],
                          [0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 0]], device=self.dev, dtype=torch.float)      # standing ~23 % as before the combos (push9 lost standing push robustness)      # A/D+Q/E: push7 fell at A/D 80-100 % + any Q/E (never trained)
        s = K[(r[:, 5] * len(K)).long().clamp(max=len(K) - 1)]
        # keyboard speed levels 1-5 = 20-100 % as on the robot (client/keys.py), with the same per-axis floor KEY_MIN: before, keys were only 60-100 %
        # and the real robot shook most at 20 % (robot_data/rlwalk_log_real_robot_6 / _60percent / _100percent: 20 % worst, 60 % best)
        lvl = .2 * torch.randint(1, 6, (k, 3), device=self.dev).float()      # every axis at its own level (user: A/D and Q/E at different speeds)
        kc = torch.where(s > 0, self.c_hi, -self.c_lo) * s * lvl; kc = torch.where(s != 0, kc.sign() * torch.maximum(kc.abs(), kc.new_tensor([.04, .04, .16])), kc)
        # driver: somebody steers the robot through a maze - mostly forward, curves, turns in place and side steps held for 1.5-4 s, short stops, then forward again
        fwd = self.goal[i, 0] > .1; M = torch.tensor([[1, 0, 1], [1, 0, -1], [1, 0, 1], [1, 0, -1], [0, 0, 1], [0, 0, -1], [1, 1, 0], [1, -1, 0], [0, 1, 0], [0, -1, 0], [-1, 0, 0], [-1, 0, 1], [-1, 0, -1], [0, 1, 1], [0, 1, -1], [0, -1, 1], [0, -1, -1], [0, 0, 0], [0, 0, 0], [0, 0, 0]], device=self.dev, dtype=torch.float)
        s = torch.where((fwd & (self.goal[i, 1:].abs().sum(1) < .01))[:, None], M[(r[:, 5] * len(M)).long().clamp(max=len(M) - 1)], M.new_tensor([[1., 0., 0.]]))
        drv = self.driver[i]; key = key | drv; dk = torch.where(s > 0, self.c_hi, -self.c_lo) * s * .2 * torch.randint(1, 6, (k, 3), device=self.dev).float()
        dk = torch.where(s != 0, dk.sign() * torch.maximum(dk.abs(), dk.new_tensor([.04, .04, .16])), dk); kc = torch.where(drv[:, None], dk, kc)      # two keys at once, every axis at its own level 20-100 %
        halt = (self.goal[i, 0] < -.03) & (torch.rand(k, device=self.dev) < .5)              # stopping after walking backwards (weak on ramps)
        self.goal[i] = torch.where(key[:, None], kc, c) * (~halt)[:, None]
        self.cmd_t[i] = torch.where(drv, torch.randint(75, 200, (k,), device=self.dev), torch.where(key, torch.randint(25, 200, (k,), device=self.dev), torch.randint(150, 500, (k,), device=self.dev)))

    def reset(self, mask):
        i = mask.nonzero().flatten(); k, dev = len(i), self.dev
        if not k: return
        R = lambda *s: torch.rand(k, *s, device=dev)
        if self.fixed_level is None:
            far = (self.qpos[i, :2] - self.start[i]).norm(dim=1) > .9
            up = (self.ep[i] > 0) & ~self.fell[i] & far; dn = self.fell[i] & (self.since[i] > 120)      # fall caused by the terrain
            lv = self.level[i] + up.long() - dn.long()
            self.level[i] = torch.where(lv >= T.LEVELS, torch.randint(0, T.LEVELS, (k,), device=dev), lv).clamp(0)
        else: self.level[i] = self.fixed_level
        xy = self.org[self.level[i], self.type[i]] + (R(2) - .5) * .5; yaw = R() * PI2
        base = torch.where(R(1) < .5, self.qr, self.qs); jq = base + (R(17) - .5) * .08
        s = (R() - .5) * .30 * (R() < .5).float(); jq[:, 2] += s; jq[:, 4] -= s; jq[:, 7] -= s; jq[:, 9] += s                # half of the episodes start on staggered feet (up to +-2.5 cm each)
        g = torch.linspace(-.14, .14, 7, device=dev); gx, gy = torch.meshgrid(g, g, indexing="ij")
        q = torch.zeros(k, self.mj.nq, device=dev); q[:, :2] = xy
        q[:, 2] = self.height(xy[:, :1] + gx.flatten(), xy[:, 1:] + gy.flatten()).amax(1) + .334
        q[:, 3], q[:, 6] = torch.cos(yaw / 2), torch.sin(yaw / 2); q[:, self.qi] = jq; q[:, self.rh[0]] = jq[:, 0]
        v = torch.zeros(k, self.mj.nv, device=dev); v[:, :2] = (R(2) - .5) * .2
        self.qpos[i] = q; self.qvel[i] = v; self.ws[i] = 0; self.xfrc[i] = 0; self.start[i] = xy; self.ep[i] = 0
        for x in (self.u, self.I, self.cref, self.rollf, self.yawi, self.lsh, self.ang_f, self.vf, self.wlp, self.wf, self.air, self.lean, self.dlean, self.flp, self.strong, self.cmd, self.sw, self.pt, self.qdp): x[i] = 0
        for x in (self.moved, self.stopping, self.wprev, self.mprev): x[i] = False
        self.wt[i] = 0.
        a0 = (base - self.q0) / self.scale; self.a1[i] = a0; self.a2[i] = a0; self.t1[i] = base; self.dcm[i] = base; self.tf[i] = base; self.base[i] = base; self.buf[i] = base[:, None]
        self.phase[i] = torch.randint(0, 2, (k,), device=dev) * .5; self.qm[i] = jq + self.qoff[i]; self.ct[i] = True; self.since[i] = 1000
        self.quiet[i] = torch.randint(0, C.QUIET, (k,), device=dev); self.pwait[i] = torch.randint(50, 250, (k,), device=dev)
        self._new_cmd(i)
        if self.fixed_cmd is not None: self.goal[i] = self.fixed_cmd
        wp.capture_launch(self.g_kin); self.fprev[i] = self.sxpos[:, self.sole][i]
        f = torch.zeros(k, C.FRAME, device=dev); f[:, 5] = 1; f[:, C.IQ:C.IDQ] = jq + self.qoff[i] - self.q0; f[:, C.ICT:C.IBU] = 1; f[:, C.IACT:C.ICMD] = a0
        self.hist[i] = f[:, None]
        if self.past is not None:
            for x, y in zip(self.past, self._raw()): x[i] = y[i]
            self.past[0][i] = 0; self.past[0][i, 5] = G; self.past[0][i, 8] = 25; self.past[0][i, 11] = 25
        if self.ib is not None:
            x = torch.cat([self.past[0][i, :6], self.past[3][i]], 1); self.ib[i] = x[:, None]

    def _raw(self):
        return torch.nan_to_num(self.sens).clamp(-500, 500), self.qpos[:, self.qi], self.u[:, :11], self.qpos[:, 3:7]

    # ---------------------------------------------------------------- calm logic and gait clock (identical in C)
    def walking(self): return self.cmd[:, 0].abs() + self.cmd[:, 1].abs() + .25 * self.cmd[:, 2].abs() >= .03
    def gait_rate(self):
        """Step-rate increase over GAIT_HZ. GAIT_SIDE >= 0 (older policies): the larger of the forward and side increase;
        GAIT_SIDE < 0: side steps are slower than standing turns (lift, move, put down, then the other foot); same in robot/nao_policy.c."""
        x, y = (self.cmd[:, 0] / .06).clamp(0, 1), (self.cmd[:, 1].abs() / .06).clamp(max=1)
        return torch.maximum(C.GAIT_FWD * x, C.GAIT_SIDE * y) if C.GAIT_SIDE >= 0 else C.GAIT_FWD * x + C.GAIT_SIDE * y * (1 - x)

    def homing(self): return ~self.walking() & (self.quiet >= C.QUIET) & (self.quiet < C.QUIET + C.HOMING)
    def moving(self): return self.walking() | self.homing() | self.stopping

    def eff_cmd(self):
        c = self.cmd.clone(); c[:, 0] *= 1 - C.TURN_SLOW * c[:, 2].abs() / self.c_hi[2]
        return c * self.walking()[:, None]

    def _logic(self):
        """Computed from the LAST MEASUREMENT (frame): quiet counter, share of the frozen pose sw, gait clock."""
        f = self.hist[:, -1]; w = f[:, :2].abs().amax(1) / C.S_GYRO; a = f[:, 6:8].abs().amax(1); q = f[:, C.IQ:C.IDQ] + self.q0
        self.cmd += torch.minimum(torch.maximum(self.goal - self.cmd, -self.slew), self.slew)
        wk, ho = self.walking(), self.homing()
        self.stopping = ~wk & ~ho & (self.stopping | self.wprev) & ((self.phase % .5) < .42); self.wprev = wk
        wmax = torch.where(ho, 1.5, C.Q_W)
        dis = (w > wmax) | (a > torch.where(ho, .40, C.Q_A)) | wk | self.stopping
        self.moved |= wk | (dis & ((w > 1.) | (a > C.Q_A))); end = C.QUIET + C.HOMING
        qn = torch.where(dis, 0, (self.quiet + 1).clamp(max=end))
        self.quiet = torch.where(qn == C.QUIET, torch.where(feet_off(q) & self.moved, C.QUIET - 1, end), qn)      # feet displaced: no homing steps
        calm = self.quiet == end; self.moved &= ~calm
        self.sw = torch.where(calm, self.sw + 1 / C.SW_UP, self.sw - 1 / C.SW_DOWN).clamp(0, 1)
        mv = self.moving(); tn = self.cmd[:, 2].abs() > .05; st = mv & ~self.mprev & wk & (tn | (self.cmd[:, 1].abs() > .01))       # turning / side step: first the leg on that side
        self.phase = torch.where(st, (torch.where(tn, self.cmd[:, 2], self.cmd[:, 1]) < 0).float() * .5, self.phase); self.mprev = mv; self.wt = torch.where(mv, self.wt + 1, 0.)
        self.phase = torch.where(mv, (self.phase + C.CTRL_DT * torch.where(self.homing(), .5, (C.GAIT_HZ + self.gait_rate()) * (.5 + .5 * self.wt / C.RAMP).clamp(max=1))) % 1., self.phase)      # the first steps after standing: the gait clock speeds up from half rate
        return mv

    def _push(self, mv):
        dev = self.dev; i = ((self.pwait <= 0) & (self.pt <= 0)).nonzero().flatten(); k = len(i); R = lambda *s: torch.rand(k, *s, device=dev)
        if k:
            dur = torch.randint(3, 13, (k,), device=dev); still = (~mv[i]).float()
            J = (.15 + .85 * R()) * 8. * self.push_scale * torch.where(self.pmul[i] > 0, self.pmul[i].clamp(min=.7) * still + self.pmul[i].clamp(min=.45) * (1 - still), 0.)     # [N s]; standing robots get the strong ones
            J = torch.where(mv[i], J.clamp(max=6.), J)                                         # while walking: up to 6 Ns (was 4; user: much stronger pushes)
            u = R(); th = torch.where(u < .2, yaw_of(self.qpos[i, 3:7]) + math.pi + .5 * torch.randn(k, device=dev), torch.where(u < .55, yaw_of(self.qpos[i, 3:7]) + .4 * torch.randn(k, device=dev), torch.where((R() < .4) & mv[i], yaw_of(self.qpos[i, 3:7]) + math.pi / 2 * torch.sign(R() - .5) + .4 * torch.randn(k, device=dev), R() * PI2))); F = J / (dur * C.CTRL_DT); slow = R() < .3                                                    # slow leaning with a hand
            dur = torch.where(slow, torch.randint(15, 50, (k,), device=dev), dur); F = torch.where(slow, (1 + 6 * R()) * self.push_scale * (self.pmul[i] > 0), F)
            f = torch.zeros(k, 6, device=dev); f[:, 0], f[:, 1] = F * torch.cos(th), F * torch.sin(th)
            f[:, 3:5] = (R(2) - .5) * .12 * F[:, None]; f[:, 5] = (R() - .5) * .08 * F
            self.pf[i] = f; self.pt[i] = dur; self.pwait[i] = torch.randint(100, 350, (k,), device=dev)
        on = self.pt > 0; self.xfrc[:, self.tb] = self.pf * on[:, None]; new = on & (self.since > 0)
        self.since = torch.where(on, 0, self.since + 1); self.pt -= on.long(); self.pwait -= (~on).long()
        yw = yaw_of(self.qpos[:, 3:7]); c, s = torch.cos(yw), torch.sin(yw); fx, fy = self.xfrc[:, self.tb, 0], self.xfrc[:, self.tb, 1]
        fh = torch.stack([c * fx + s * fy, -s * fx + c * fy], 1); self.flp += C.CTRL_DT / .4 * (fh - self.flp)
        u = COMP_K * torch.where(mv, .6, 1.)[:, None] * (fh - self.flp)
        self.dlean += C.CTRL_DT * (u - 2 * COMP_W * self.dlean - COMP_W ** 2 * self.lean); self.dlean *= 3.5 / self.dlean.norm(dim=1, keepdim=True).clamp(min=3.5)
        self.lean += C.CTRL_DT * self.dlean; self.lean *= COMP_MAX / self.lean.norm(dim=1, keepdim=True).clamp(min=COMP_MAX)
        return new

    # ---------------------------------------------------------------- step
    def step(self, act):
        n, dt = self.n, C.CTRL_DT; act = act.clamp(-4, 4); mv = self._logic()
        tgt = limits(self.q0 + self.scale * act, self.lo, self.hi)
        off = (self.sw <= 0)[:, None]; self.tf = torch.where(off, self.tf + .05 * (tgt - self.tf), self.tf)                  # mean policy command (0.4 s)
        self.base = torch.where(off, symmetrize(self.tf), self.base)                                                      # frozen on entry: constant commands
        tgt = limits(tgt + self.sw[:, None] * (self.base - tgt), self.lo, self.hi)
        # late control steps, as measured with NAOqi (6 % late): the DCM keeps the previous target
        r2 = torch.rand(n, 2, device=self.dev) if self.dr else torch.ones(n, 2, device=self.dev)
        self.hold = torch.where(self.hold > 0, self.hold - 1, (r2[:, 1] < self.late).long()); tgt = torch.where((self.hold > 0)[:, None], self.t1, tgt)
        new = self._push(mv) if self.push else torch.zeros(n, dtype=torch.bool, device=self.dev)
        st, tau2, ar = self.dcm.clone(), 0., torch.arange(n, device=self.dev)
        for s in range(C.DECIM):
            self.dcm = st + (tgt - st) * ((s + 1) / C.DECIM)                                    # DCM: linear to the target within 20 ms
            self.buf = torch.cat([self.dcm[:, None], self.buf[:, :-1]], 1); c = self.buf[ar, self.dly]
            e = c - self.qpos[:, self.qi]; e[:, :11] -= self.qoff[:, :11]
            self.I[:, :11] = torch.minimum(torch.maximum(self.I[:, :11] + self.ki * C.PHYS_DT * e[:, :11], -.5 * self.ts[:, :11]), .5 * self.ts[:, :11])
            self.u += self.al * (self.ts * torch.tanh((self.kp * e + self.I) / self.ts) - self.u); self.ctrl[:] = self.u
            self.fl[:, self.legd] = self.fr + self.mu * self.u[:, :11].abs() + self.fst * torch.exp(-(self.qvel[:, self.legd] / self.vs) ** 2)
            wp.capture_launch(self.g_step); tau2 = tau2 + self.u ** 2 / C.DECIM
            if s == 1: mid = [x.clone() for x in self._raw()]
        bad = ~(torch.isfinite(self.qpos).all(1) & torch.isfinite(self.qvel).all(1)) | (self.qvel.abs().amax(1) > 80)
        if bad.any():
            self.qpos[bad] = 0; self.qpos[bad, 3] = 1; self.qvel[bad] = 0; self.ws[bad] = 0; self.u[bad] = 0; self.I[bad] = 0
        wp.capture_launch(self.g_kin); self.ep += 1
        q4 = self.qpos[:, 3:7]; grav = rot_inv(q4, q4.new_tensor([[0., 0., -1.]]).expand(n, 3)); wb = self.qvel[:, 3:6]
        ang = torch.stack([torch.atan2(-grav[:, 1], -grav[:, 2]), torch.asin(grav[:, 0].clamp(-1, 1))], 1)
        fp = self.sxpos[:, self.sole].clone(); R = quat_mat(self.sxq[:, self.sole]); fv = (fp - self.fprev) / dt; self.fprev = fp
        Fz = torch.nan_to_num(self.sens[:, [8, 11]].abs())
        rew, self.log = self._reward(act, grav, wb, fp, fv, R, Fz, mv, new, tau2)
        w2, aa = wb[:, :2], ang.abs()
        trip = ((aa > .873) | ((aa > .436) & (ang * w2 > 0) & ((ang + .1 * w2).abs() > 1.047))).any(1)       # same rule as on the robot
        self.fell = trip | (self.qpos[:, 2] - fp[..., 2].amin(1) < .22) | bad
        out = (self.qpos[:, 0].abs() > self.hx - .4) | (self.qpos[:, 1].abs() > self.hy - .4)
        rew = torch.nan_to_num(rew) - 9. * self.fell.float(); to = (self.ep >= self.max_len) | (out & ~self.fell)
        now = [x.clone() for x in self._raw()]
        if self.past is None: self.past = [x.clone() for x in now]
        l = self.lat[:, None]; pick = [torch.where(l == 0, a, torch.where(l == 1, b, c)) for a, b, c in zip(now, mid, self.past)]; self.past = now
        imu = lambda x: torch.cat([x[0][:, :6], x[3]], 1)                                # gyro, acc, orientation every 10 ms
        if self.ib is None: self.ib = imu(now)[:, None].repeat(1, IB, 1)
        self.ib = torch.cat([self.ib[:, 2:], imu(mid)[:, None], imu(now)[:, None]], 1)
        old = self.ib[torch.arange(n, device=self.dev), IB - 1 - (self.lat + self.ilat)]
        pick[0] = pick[0].clone(); pick[0][:, :6] = old[:, :6]; pick[3] = old[:, 6:]
        f = self._frame(*pick, act, fp, R); self.t1 = tgt; self.a2, self.a1 = self.a1, act
        self.hist = torch.cat([self.hist[:, 1:], f[:, None]], 1); self.cmd_t -= 1
        if self.fixed_cmd is None: self._new_cmd((self.cmd_t <= 0).nonzero().flatten())
        else: self.goal[:] = self.fixed_cmd
        self.term_crit = crit = self._critic(f); rs = self.fell | to; self.reset(rs)
        if rs.any(): crit = torch.where(rs[:, None], self._critic(self.hist[:, -1]), crit)
        return self.obs(), crit, rew, rs, to & ~self.fell

    def obs(self): return self.hist.reshape(self.n, -1)

    def _frame(self, sens, q, tau, q4, act, fp, R):
        n, dt = self.n, C.CTRL_DT; rn = lambda *s: torch.randn(n, *s, device=self.dev) * float(self.dr)
        f = torch.zeros(n, C.FRAME, device=self.dev); gy = sens[:, :3] + self.gb + .004 * rn(3)
        g = rot_inv(q4, q4.new_tensor([[0., 0., 1.]]).expand(n, 3)); ang = torch.stack([torch.atan2(g[:, 1], g[:, 2]), torch.asin((-g[:, 0]).clamp(-1, 1))], 1)
        lin = torch.stack([sens[:, 4] / G - g[:, 1], -(sens[:, 3] / G - g[:, 0])], 1).clamp(-1, 1); plate = ang + self.acc_err * lin
        self.ang_f = torch.where((self.ep <= 1)[:, None], ang, self.ang_f + gy[:, :2] * dt); self.ang_f += (plate - self.ang_f) * dt / .5
        qm = torch.round((q + self.qoff + .0008 * rn(17)) / .00153) * .00153                    # encoder resolution
        f[:, :3] = gy * C.S_GYRO; f[:, 3:6] = ((sens[:, 3:6] + self.ab + .1 * rn(3)) / G).clamp(-2, 2); f[:, 6:8] = self.ang_f + self.angb
        f[:, C.IQ:C.IDQ] = qm - self.q0; f[:, C.IDQ:C.ICUR] = (qm - self.qm) / dt * C.S_QD; self.qm = qm
        f[:, C.ICUR:C.ICT] = ((tau.abs() / 2.2 * self.cg + self.co + .12 * rn(11)) * self.cok).clamp(0, 3) * C.S_CUR
        self.ct = sens[:, [8, 11]].abs() / G * self.fg + .03 * rn(2) > torch.where(self.ct, .2, .4); f[:, C.ICT:C.IBU] = self.ct.float()      # only loaded / hanging
        toe = fp + R[..., 0] * .085; f[:, C.IBU:C.IACT] = ((self.height(toe[..., 0], toe[..., 1]) - toe[..., 2]) > .012).float() * self.bump
        mv, p = self.moving().float(), PI2 * self.phase
        f[:, C.IACT:C.ICMD] = act; f[:, C.ICMD:C.ICLK] = self.eff_cmd() * self.s_cmd; f[:, C.ICLK] = torch.sin(p) * mv; f[:, C.ICLK + 1] = torch.cos(p) * mv
        return torch.nan_to_num(f)

    def _critic(self, f):
        q4 = self.qpos[:, 3:7]; yw = yaw_of(q4); c, s = torch.cos(yw)[:, None], torch.sin(yw)[:, None]
        if not hasattr(self, "_g"):
            a, b = torch.meshgrid(torch.linspace(-.2, .3, 8, device=self.dev), torch.linspace(-.15, .15, 5, device=self.dev), indexing="ij"); self._g = (a.flatten()[None], b.flatten()[None])
        x, y = self._g; hm = self.height(self.qpos[:, :1] + c * x - s * y, self.qpos[:, 1:2] + s * x + c * y); fp = self.sxpos[:, self.sole]
        g = rot_inv(q4, q4.new_tensor([[0., 0., -1.]]).expand(self.n, 3)); vb = rot_inv(q4, self.qvel[:, :3])
        o = torch.cat([f, vb * 4, self.qvel[:, 3:6] * .25, g, self.qpos[:, self.qi] - self.q0, self.qvel[:, self.di] * .1, self.u / 4, (self.qpos[:, 2:3] - hm - .325) * 10,
                       (fp[..., 2] - self.height(fp[..., 0], fp[..., 1])) * 10, self.sens[:, [8, 11]] / 50, self.xfrc[:, self.tb, :3] / 20, self.vf * 4, self.wf[:, None],
                       self.t1 - self.q0, self.fric[:, None], self.dm[:, None] * 3, self.dcom * 50, self.kp[:, [4, 5]] / 80, self.dly[:, None] / 5, self.al, self.fst[:, :1] * 3,
                       self.ts[:, :1] / 4, self.soft[:, None] * 20, self.lat[:, None], self.angb * 30, self.level[:, None] / 8, self.air, self.lean * 4, self.dlean,
                       self.strong[:, None], self.sw[:, None], self.quiet[:, None] / 100, self.goal * self.s_cmd, (self.ep[:, None] / self.max_len)], 1)
        return torch.nan_to_num(o).clamp(-20, 20)

    def _hits(self):
        k = min(int(self.nacon[0]), self.cdist.shape[0]); o = torch.zeros(self.n, device=self.dev)
        if k:
            own = self.is_own[self.cgeom[:k].clamp(min=0).long()].all(1)
            o.index_add_(0, self.cworld[:k].long(), own.float() * ((TM.NEAR - self.cdist[:k]) / TM.NEAR).clamp(0, 3))
        return o

    # ---------------------------------------------------------------- reward
    def _reward(self, a, grav, wb, fp, fv, R, Fz, mv, new, tau2):
        dt, cmd, H = C.CTRL_DT, self.eff_cmd(), self.height; q, qd = self.qpos[:, self.qi], self.qvel[:, self.di]
        m1, ho = mv.float(), self.homing().float(); s1 = 1 - m1; yaw = yaw_of(self.qpos[:, 3:7]); cy, sy = torch.cos(yaw), torch.sin(yaw); vw = self.qvel[:, :3]
        vh = torch.stack([cy * vw[:, 0] + sy * vw[:, 1], -sy * vw[:, 0] + cy * vw[:, 1]], 1)
        self.vf += dt / .42 * (vh - self.vf); self.wf += dt / .42 * (wb[:, 2] - self.wf)
        # speed the gait is judged against: speeding up follows the command over ~0.8 s (otherwise a calm start is punished and the policy lunges
        # with a long first step at every speed - seen on the robot); slowing down and changing direction follow it at once
        c2 = cmd[:, :2]; up = (c2 * self.cref > 0) & (c2.abs() > self.cref.abs()) | (self.cref == 0) & (c2 != 0)
        self.cref = torch.where(up, self.cref + dt / .8 * (c2 - self.cref), c2); ev, ew = self.vf - self.cref, self.wf - cmd[:, 2]
        self.lsh += dt / 1. * ((Fz[:, 0] - Fz[:, 1]) / (Fz.sum(1) + 1.) - self.lsh)      # mean load split L-R over ~1 s
        sd = ((cmd[:, 1].abs() >= .02) & (cmd[:, 0].abs() < .02) & (cmd[:, 2].abs() < .05)).float(); self.yawi = sd * (self.yawi + dt * wb[:, 2])      # heading change during a side walk
        self.wlp += dt / .08 * (wb[:, :2] - self.wlp); self.rollf += dt / 1. * (grav[:, 1] - self.rollf)     # mean sideways lean over ~1 s
        # gait: clock, foot height
        con = Fz > 3.; S = C.SWING; ph = torch.stack([self.phase, (self.phase + .5) % 1.], 1); m2 = mv[:, None]
        swing = (ph < S) & m2; inner = (ph > .05) & (ph < S - .05) & m2; stance = (ph > S + .04) & (ph < .97) | ~m2
        ax = torch.linspace(-.07, .15, 7, device=self.dev)[None, None]; hd = R[..., 0]; hh = H(fp[..., :1] + hd[..., :1] * ax, fp[..., 1:2] + hd[..., 1:2] * ax)
        hc = fp[..., 2] - H(fp[..., 0], fp[..., 1]); sz = torch.where(con, fp[..., 2], -10.).flip(1); sz = torch.where(sz < -5, fp[..., 2].amin(1, keepdim=True), sz)
        rough = (hh.amax(-1) - torch.maximum(sz, hh[..., 2])).clamp(0, .05)
        zt = (torch.where(self.homing(), .012, .038 + .006 * (cmd[:, 1].abs() / .06).clamp(max=1))[:, None] + rough) * torch.sin(math.pi * (ph / S).clamp(0, 1)) ** 2; zerr = (hc - zt) * swing; mid = (zt > .012) & swing      # middle of the swing
        # arms: calm alternating swing; on a disturbance they move against the fall
        amp = (.08 + .6 * cmd[:, 0].abs()) * m1 * torch.where(cmd[:, 0] < -.02, -1., 1.) * torch.cos(PI2 * (self.phase - S))
        dist = torch.stack([grav[:, :2].norm(dim=1) / .22 - .4, wb[:, :2].norm(dim=1) / 2 - .4, 1 - self.since / 25.], 1).amax(1).clamp(0, 1)
        ex = -grav[:, 1] + .25 * wb[:, 0] - .6 * (vh[:, 1] - cmd[:, 1]); ey = grav[:, 0] + .25 * wb[:, 1] + .6 * (vh[:, 0] - cmd[:, 0])
        bp = (3.5 * ey).clamp(-1.1, .5) * dist; amp = amp * (1 - dist); z0 = self.qr
        arm = torch.stack([q[:, 11] - z0[11] - amp - bp, q[:, 14] - z0[14] + amp - bp, q[:, 12] - z0[12] - dist * (3.5 * ex).clamp(0, .9),
                           q[:, 15] - z0[15] - dist * (3.5 * ex).clamp(-.9, 0), q[:, 13] - z0[13] + .7 * (-amp).clamp(0), q[:, 16] - z0[16] - .7 * amp.clamp(0)], 1)      # the elbow bends when the arm moves forward
        # damping follows the reference, steps are the last resort (capture point outside the feet)
        le = grav[:, :2] - torch.sin(self.lean); rec = (self.lean.norm(dim=1) / .15).clamp(0, 1); dc = self.qpos[:, None, :2] + .163 * vw[:, None, :2] - fp[..., :2]
        dx, dy = cy[:, None] * dc[..., 0] + sy[:, None] * dc[..., 1], -sy[:, None] * dc[..., 0] + cy[:, None] * dc[..., 1]; hang = 10. * (~con).float(); rp = (self.since < 100).float()
        strong = ((((dx / torch.where(dx > 0, .07, .09)) ** 2 + (dy / .055) ** 2).sqrt() + hang).amin(1) / .5 - 2.0).clamp(0, 1) * rp      # forward: step sooner (Webots: rolls onto the toes after 2.5 Ns from behind); sideways as in push4 (it swung the pushed-side leg out as a counterweight and held 3 Ns)      # step earlier (was 2.6: smaller pushes were only absorbed, user wants a step)
        self.strong = torch.maximum(strong, self.strong * .975) * s1 + strong * m1; dcp = (dc.norm(dim=-1) + hang).amin(1).clamp(max=.35)
        self.anchor = torch.where(new[:, None, None], fp[..., :2], self.anchor); mvd = ((fp[..., :2] - self.anchor).norm(dim=-1) - .01).clamp(0, .1) * con
        slide = m1 * rp * ((vh[:, 1] - cmd[:, 1]).abs() / .15 - 1.).clamp(0, 1)                         # pushed sideways while walking
        dw = torch.stack([wb[:, 0] + self.dlean[:, 1], wb[:, 1] - self.dlean[:, 0]], 1)
        # feet
        dxy = fp[:, 0, :2] - fp[:, 1, :2]; lat = -sy * dxy[:, 0] + cy * dxy[:, 1]; lon = cy * dxy[:, 0] + sy * dxy[:, 1]; ok = ((lon.abs() < .02) & (lat > .085) & (lat < .13)).float()
        # inner toe and heel corners of both soles (box +-.0718 x +-.0392 m): turning with HipYawPitch pulled the toes together until the legs
        # touched and the robot lost balance (real robot, Q/E and W+Q/E) - the foot-centre width above does not see that
        ic = torch.tensor([[[.0718, -.0392, 0.], [-.0718, -.0392, 0.]], [[.0718, .0392, 0.], [-.0718, .0392, 0.]]], device=fp.device)
        cor = fp[:, :, None, :] + torch.einsum("nfij,fkj->nfki", R, ic); gap = (cor[:, 0, :, :2] - cor[:, 1, :, :2]).norm(dim=-1).amin(1)
        hb = self.qpos[:, 2] - H(fp[..., 0], fp[..., 1]).mean(1); dyw = torch.remainder(torch.atan2(R[..., 1, 0], R[..., 0, 0]) - yaw[:, None] + math.pi, PI2) - math.pi
        sd = m1 * ((cmd[:, 1].abs() - .02) / .05).clamp(0, 1)                                            # side step: the feet have to spread and the trailing foot must not shuffle
        land = (con & (self.air > 0)).float(); tap = land * (self.air < .12).float(); self.air = torch.where(con, 0., self.air + dt); e, X, Y = .05, fp[..., 0], fp[..., 1]
        fr = C.GAIT_HZ + torch.maximum(C.GAIT_FWD * (cmd[:, 0] / .06).clamp(0, 1), C.GAIT_SIDE * (cmd[:, 1].abs() / .06).clamp(max=1))
        over = land * ((fp[..., :2] - self.plant).norm(dim=-1) - (cmd[:, :2].norm(dim=1) / fr)[:, None] - .02).clamp(0); self.plant = torch.where(con[..., None], fp[..., :2], self.plant)      # step longer than the speed asks for
        nr = torch.stack([(H(X - e, Y) - H(X + e, Y)) / (2 * e), (H(X, Y - e) - H(X, Y + e)) / (2 * e), torch.ones_like(X)], -1); nr = nr / nr.norm(dim=-1, keepdim=True)
        tl = (2 * (1 - (R[..., :, 2] * nr).sum(-1))).clamp(0, .3); acc = (qd - self.qdp) / dt; self.qdp = qd.clone()
        # policy commands [rad]
        pol = self.q0 + self.scale * a; d1, d2 = self.scale * (a - self.a1), self.scale * (a - 2 * self.a1 + self.a2)
        calm = s1 * (self.since > 75).float(); home = torch.exp(-((pol - self.qs)[:, :11] ** 2).sum(1) / .08); lim = ((self.lo + .05 - pol).clamp(0) + (pol - self.hi + .05).clamp(0)).sum(1)
        go = (cmd[:, :2].norm(dim=1) >= .03).float(); tr = ((self.vf * self.cref).sum(1) / (self.cref ** 2).sum(1).clamp(min=.0016)).clamp(-1, 1.5)   # .03 = walking threshold (A/D at 20 % is .04)
        r = dict(
            prog=1.5 * go * tr.clamp(-.5, 1.),                         # linear in the achieved share of the commanded speed: a slow robot also gets a gradient
            drift=-6. * m1 * go * (1 - rp) * (10. * ev[:, 0].abs() * (cmd[:, 0].abs() < .03).float() + ev[:, 1].abs() * (cmd[:, 1].abs() < .03).float()),          # x3 on forward/back: gap4 crept back 24 % of the side speed on A/D          # walking sideways must not creep forward, and straight must not creep sideways
            lin=1.8 * torch.maximum(.6 * torch.exp(-(ev ** 2).sum(1) / .006) + .4 * torch.exp(-(ev ** 2).sum(1) / .06) + .5 * go * torch.exp(-(ev ** 2).sum(1) / .0004), torch.maximum(.5 * self.strong, .7 * rec * s1)), ang=.9 * torch.exp(-ew ** 2 / .06), alive=.5 * torch.ones_like(ew),
            capture=-4. * rp * (dcp - .07).clamp(0), side=-(12. + 40. * slide) * ((dy[:, 0] - .035).clamp(0, .2) + (-dy[:, 1] - .035).clamp(0, .2)),      # the capture point outside the outer foot: catch it with a wide side step
            stay=-s1 * rp * (1 - self.strong) * (40. * mvd.sum(1) + 24. * land.sum(1)), march=-3. * s1 * (1 - .7 * rp) * ok * land.sum(1),      # also during the 2 s after a push, weaker: push9 kept stepping 12-17 times after a push
            upright=-(6. * m1 + 30. * s1 * (1 - .8 * self.strong) * (1 - .5 * rp)) * (le ** 2).sum(1),      # softer for 2 s after a push (.8 in push5-6: 3 Ns from the side fell in Webots; user: a bit firmer and step) angvel=-(.08 + .04 * m1 + .25 * calm) * (dw ** 2).sum(1),        # rocking after a push costs
            comply=8. * rec * (.4 * torch.exp(-(le ** 2).sum(1) / .012) + .6 * (1 - le.norm(dim=1) / torch.sin(self.lean).norm(dim=1).clamp(min=.05)).clamp(0, 1)),
            wobble=-2.5 * ((wb[:, :2] - self.wlp) ** 2).sum(1),          # torso shaking above ~2 Hz
            knee=-10. * m1 * (con.float() * (q[:, [3, 8]] - .60).clamp(min=0) ** 2).sum(1),      # walk upright: the stance knee bent at most ~40 deg (it was ~50)
            vz=-1. * vw[:, 2] ** 2, height=-60. * (hb - .318 + .04 * rec).clamp(max=0) ** 2 - 60. * (hb - .338).clamp(min=0) ** 2,
            phase=.5 * ((con & stance).float().sum(1) - 1.5 * (1 + sd) * (con & inner).float().sum(1)) / 2 * (1 - torch.maximum(.7 * self.strong, slide)), clear=1. * m1 * torch.maximum(torch.exp(-(zerr ** 2).sum(1) / .00015), .7 * slide),
            lift=1.2 * m1 * (1 + 1.5 * sd) * ((hc / zt.clamp(min=.012)).clamp(0, 1) * mid).sum(1),          # linear: also a shuffling foot learns that higher is better
            slip=-.8 * ((fv[..., :2] ** 2).sum(-1) * con).clamp(max=1).sum(1), footyaw=-(.6 + 1.4 * s1) * (dyw ** 2).sum(1),
            width=-90. * (1 - .8 * dist) * (1 - slide) * ((.092 - lat).clamp(0) ** 2 + (1 + 7 * sd) * (lat - .14 + .005 * sd).clamp(0) ** 2), tap=-6. * m1 * (1 - rp) * tap.sum(1), first=0. * m1 * (1 - rp) * (self.wt < 60).float() * over.sum(1), start=-m1 * (1 - rp) * (self.wt < 60).float() * (4. * (wb[:, :2] ** 2).sum(1) + 40. * (land * self.vzp ** 2).sum(1)),      # the first steps after standing: as gentle as the following ones square=-15. * m1 * (1 - rp) * (((cmd[:, 2].abs() > .1) & (cmd[:, :2].abs().amax(1) < .03)) | ((cmd[:, 1].abs() > .03) & (cmd[:, 0].abs() < .03))).float() * (lon.abs() - .012).clamp(0),      # turning in place: feet side by side, not one forward impact=-.02 * (Fz - 70).clamp(0, 80).sum(1) - 12. * (land * self.vzp ** 2).sum(1),
            # turning in place: keep the feet apart with a wide stance from the start, not by swinging the hips sideways every step
            # (the real robot then looked like it stepped sideways, robot_data/rlwalk_log_qe.csv); HipYawPitch stays free so the feet lift
            turnroll=-.15 * ((cmd[:, 2].abs() > .1) & (cmd[:, :2].abs().sum(1) < .02)).float() * (qd[:, [1, 6]] ** 2).sum(1),
            feetgap=-1000. * (.035 + .08 * q[:, 0].abs() - gap).clamp(0) ** 2,      # 3.5 cm: ankles touched on the robot at W 40 % (gap8)
            # walking straight: the torso must not swing in yaw every step (real robot at W 100 %: +-10-15 deg per step on a slippery
            # floor, the heading hold chased it; robot_data/rlwalk_log_gap3.csv); turning in place: stay on the spot
            # HipYawPitch > 0 turns the toes in (+17 deg: toe gap 0.6 cm) and pulls the legs together; < 0 opens the feet into a V
            # (heels still 2.7 cm apart). Turning should open the feet: lift the foot on the turning side, open, then close back to 0
            toein=-40. * m1 * (q[:, 0] + .05).clamp(min=0) ** 2,      # toes a little out while moving (HipYawPitch <= -3 deg; standing -4.6 deg)      # gap4 still reached +15 deg on Q/E with -4 from +2 deg
            # hip roll: legs must not be pulled together either (real gap3: LHipRoll - RHipRoll -2..-4.5 deg while walking and turning);
            # keep the two hips at least 3 deg apart (ankles knocked together at 1 deg), the stance hip may still tilt in, the swing hip then goes out
            # gap4 (min +3 deg) spread them too wide; the robot stands at about -2 deg: stay within -1.5..+0.5 deg of hip roll spread
            # (lower bound 4x stronger since gap8: the real robot pulled the stance hip to -4 deg at W and knocked its ankles)
            hipin=-25. * m1 * (4. * (-.026 - (q[:, 1] - q[:, 6])).clamp(min=0) ** 2 + (cmd[:, 1].abs() < .02).float() * ((q[:, 1] - q[:, 6]) - .009).clamp(min=0) ** 2),      # A/D: no upper limit (gap5 could hardly step sideways)
            # A/D: do not hang the weight on the leading leg (real robot leaned onto the left leg at A)
            sidelean=-m1 * (cmd[:, 1].abs() >= .02).float() * (1500. * self.rollf ** 2 + 8. * self.lsh ** 2),      # x5 + load split: Webots push3 still 62 % on the leading leg
            # A/D must actually move sideways (gap6: 0.02 of 0.07 m/s in sim, the real robot hardly moved right on D)
            sidev=-8. * m1 * (cmd[:, 1].abs() >= .02).float() * ev[:, 1].abs(),
            # A/D: no creeping forward and no slow turn against the step direction (gap8 sim: +0.005 m/s forward, 1.1 deg/s; seen on the robot too)
            sidefix=-m1 * sd * (45. * ew.abs() + 30. * ev[:, 0].abs() + 60. * self.yawi ** 2),      # push4 2.6 deg/s with 30/30; 80/150 (push5) made side steps fall      # push1 still turned 3.5 deg/s: heading kept over the whole side walk
            yawsway=-.3 * m1 * (cmd[:, 2].abs() < .05).float() * wb[:, 2] ** 2,
            spot=-20. * ((cmd[:, 2].abs() > .1) & (cmd[:, :2].abs().sum(1) < .02)).float() * (self.vf ** 2).sum(1),      # standing: 2.5-3.5 cm; the more HipYawPitch, the wider (feet touched on carpet, a part came off)
            arms=.7 * torch.exp(-(arm ** 2).sum(1) / (.10 + .25 * dist)), selfhit=-8. * self._hits().clamp(max=4), ground=-2. * (tl * con).sum(1) * (1 + 3. * rp), flat=-150. * s1 * (1 - rp) * (tl * con).sum(1),      # standing: soles flat (robot stood on the inner edges)
            hips=-.5 * (1 - rec) * (1 - slide) * (1 - .3 * sd) * (q[:, 1] ** 2 + q[:, 6] ** 2) - .6 * q[:, 0] ** 2 * (1 - .7 * (cmd[:, 2].abs() > .1)),
            rate=-1.2 * self.smooth * (d1 ** 2 * self.wr).sum(1), rate2=-.8 * self.smooth * (d2 ** 2 * self.wr).sum(1), torque=-.004 * tau2.sum(1), power=-.005 * (self.u * qd).clamp(0).sum(1),
            acc=-2.5e-6 * (acc ** 2).sum(1).clamp(max=2e5), limits=-2. * lim, posture=(.3 + .7 * calm) * s1 * home, still=-calm * (.03 * (qd[:, :11] ** 2).sum(1) + .3 * (~con).float().sum(1)))
        self.vzp = fv[..., 2].clamp(-1, 0)                         # vertical foot speed one step before a landing
        tot = (sum(v for k, v in r.items() if k in POS) + self.pen * sum(v for k, v in r.items() if k not in POS)) * dt * 2.5; tot = torch.nan_to_num(tot, -.5).clamp(-1., 1.)
        r = {k: torch.nan_to_num(v).clamp(-50, 50) for k, v in r.items()}
        go = (cmd[:, :2].norm(dim=1) > .08).float()
        r.update(track=tr * go / go.mean().clamp(min=1e-3), err_v=ev.norm(dim=1), err_w=ew.abs(), rock=wb[:, 1].abs() * calm / calm.mean().clamp(min=1e-3), ank=d1[:, C.ANKLES].abs().mean(1) * 57.3, sw_=self.sw.clone())
        return tot, r
