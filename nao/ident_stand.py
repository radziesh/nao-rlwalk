"""Drive identification from standing measurements (meas_steps/upright/ankles/knees/sides) - CMA-ES.
  python -m nao.ident_stand [seconds] [seed]"""
import json, sys, time
from concurrent.futures import ProcessPoolExecutor
from .measure_io import *
from .robot_sim import Sim, NAMES, BOUNDS, NOM
#      mode, segments, from, to [s relative to the 1st segment], channels
WIN = [("steps", (9, 10, 11), 0, 11, "p"), ("steps", (13, 14), 0, 7, "p"), ("upright", (9, 10, 11), 0, 11, "p"), ("upright", (13, 14), 0, 7, "p"),
       ("ankles", (1,), 6, 12, "p"), ("ankles", (3,), 9, 18, "p"), ("ankles", (5,), 5, 21, "p"), ("knees", (5,), 6, 16, "k"), ("sides", (5,), 6, 14, "r")]
CH = {"p": ["gy", "q_LAnklePitch", "q_RAnklePitch"], "k": ["gy", "q_LKneePitch", "q_RKneePitch", "q_LAnklePitch"], "r": ["gx", "q_LAnkleRoll", "q_RAnkleRoll", "q_LHipRoll", "q_RHipRoll"]}
if "resonance" in sys.argv: WIN = [("steps", (9, 10, 11), 0, 11, "p"), ("ankles", (3,), 9, 18, "p"), ("ankles", (3,), 12, 17, "p"), ("ankles", (5,), 5, 21, "p"), ("ankles", (5,), 11, 16, "p")]
_W = []; H = .005; LEAD = 1.2


def prep():
    for mode, seg, a, b, ch in WIN:
        d, t = load(mode); base, S, o = plan(mode, d, t); st = {x[0]: x[1] for x in o}; s0 = st[seg[0]]; T = np.arange(a - LEAD, b, H)
        u = np.zeros(len(T)); dr = S[seg[0]][2]
        for i in range(seg[0] - 1, seg[-1] + 1):
            if i in st:
                x = T + s0 - st[i]; w = (x >= 0) & (x < S[i][0] + .2); u[w] = [S[i][1](min(v, S[i][0] - 1e-6)) for v in x[w]]
        u0 = u[0]; u[:int(1. / H)] = u0 if a == 0 else 0
        C = np.tile(np.array(base, float), (len(T), 1))
        for j, k in dr.items(): C[:, j] += k * u
        w = (t > s0 + a) & (t < s0 + b); _W.append((mode, seg, T, C, t[w] - s0, d.loc[w, CH[ch]].values, CH[ch]))


def simulate(p, w, full=False):
    mode, seg, T, C, tr, Y, ch = w; s = Sim(p, C[0]); ix = [None if c[0] == "g" else ACT.index(c[2:]) for c in ch]; g = 0 if ch[0] == "gx" else 1
    for _ in range(300): s.step(C[0])
    out = np.zeros((len(T), len(ch)))
    for i in range(len(T)):
        s.step(C[i]); q = s.d.qpos[s.qa]; out[i] = [s.d.qvel[3 + g] if j is None else q[j] for j in ix]
    return np.stack([np.interp(tr, T, out[:, k]) for k in range(len(ch))], 1)


def cost(p, full=False):
    r = []
    for w in _W:
        Y = w[5]; o = simulate(p, w); e = o - Y; e[:, 1:] -= .4 * e[:, 1:].mean(0)      # partly ignore a constant encoder offset
        sc = np.maximum(Y.std(0), [.02] + [.0015] * (Y.shape[1] - 1)); n = np.sqrt((e ** 2).mean(0)) / sc; r.append(np.minimum(n, 3).mean() if np.isfinite(n).all() else 3.)
    return r if full else float(np.mean(r))


def dec(x): return {n: BOUNDS[n][0] + (BOUNDS[n][1] - BOUNDS[n][0]) * float(np.clip(v, 0, 1)) ** 2 if BOUNDS[n][0] >= 0 else BOUNDS[n][0] + (BOUNDS[n][1] - BOUNDS[n][0]) * float(np.clip(v, 0, 1)) for n, v in zip(NAMES, x)}
def enc(p): return [(lambda z, lo: z ** .5 if lo >= 0 else z)((p[n] - BOUNDS[n][0]) / (BOUNDS[n][1] - BOUNDS[n][0]), BOUNDS[n][0]) for n in NAMES]
def f(x): return cost(dec(x)) + 5 * float(np.sum(np.clip(x - 1, 0, None) ** 2 + np.clip(-x, 0, None) ** 2))


if __name__ == "__main__":
    import cma
    lim = float(sys.argv[1]) if len(sys.argv) > 1 else 60; seed = int(sys.argv[2]) if len(sys.argv) > 2 else 1; prep(); t0 = time.time()
    J = ROOT / "nao/drive.json"; start = {**NOM, **(json.loads(J.read_text()) if J.exists() and seed == 1 else {})}
    print("start %.3f" % cost(start), "%.2f s/evaluation" % (time.time() - t0), flush=True)
    es = cma.CMAEvolutionStrategy(enc(start), .15, dict(popsize=22, seed=seed, verbose=-9))
    with ProcessPoolExecutor(11, initializer=prep) as ex:
        while time.time() - t0 < lim:
            X = es.ask(); es.tell(X, list(ex.map(f, X)))
            if es.countiter % 15 == 0: print("%4.0f s  it %d  %.3f" % (time.time() - t0, es.countiter, es.result.fbest), flush=True)
    p = dec(es.result.xbest); r = cost(p, True); print("cost %.3f" % np.mean(r), {k: round(v, 4) for k, v in p.items()})
    for w, x in zip(_W, r): print("  %-7s %s  relative error %.2f" % (w[0], w[1], x))
    (J if seed == 1 else DATA / ("drive_%d.json" % seed)).write_text(json.dumps(p, indent=1))
