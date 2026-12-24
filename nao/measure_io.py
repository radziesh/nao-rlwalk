"""Loads meas_*.csv and reconstructs the exact DCM trajectory (from the plan, aligned to act_)."""
import sys
import numpy as np, pandas as pd
from .config import *
sys.path.insert(0, str(ROOT / "robot"))
import measure as P


def load(mode):
    f = sorted(DATA.glob("meas_%s_*.csv" % mode))[-1]; d = pd.read_csv(f); t = d.tdcm.values / 1e3; return d, t - t[0]


def plan(mode, d, t):
    """-> pose, segments, [(no, start in log time, error [rad])].
    Knots lie on the grid t0 + k*20 ms; t0 only grows when Python stalls, so the starts of all segments
    are linked. A single step inside a logging gap has an ambiguous moment - the common shift resolves it."""
    base, S = P.segments(mode); act = d[["act_" + a for a in ACT]].values; o = d.segment.values; cum = np.cumsum([0] + [s[0] for s in S]); C = []
    for i, (T, f, dr) in enumerate(S):
        w = np.where(o == i)[0]
        if len(w) < 6: continue
        x = np.arange(0, T, .02); u = np.array([f(v) for v in x])
        if np.ptp(u) < 1e-5: continue
        j = list(dr)[0]; g = np.arange(t[w[0]] - .4, t[w[0]] + .4, .002)
        e = np.array([np.sqrt(np.mean((base[j] + dr[j] * np.interp(t[w] - s, x, u) - act[w, j]) ** 2)) for s in g]); ok = g[e < e.min() + 2e-5]
        C.append((i, ok.min() - cum[i], ok.max() - cum[i], e.min()))
    out, k = [], 0
    while k < len(C):                                    # longest run of segments with a common shift
        lo, hi, n = C[k][1], C[k][2], k
        while n + 1 < len(C) and max(lo, C[n + 1][1]) <= min(hi, C[n + 1][2]) + .004: n += 1; lo, hi = max(lo, C[n][1]), min(hi, C[n][2])
        out += [(C[m][0], (lo + hi) / 2 + cum[C[m][0]], C[m][3], hi - lo) for m in range(k, n + 1)]; k = n + 1
    return base, S, out
