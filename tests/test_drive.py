"""Long random driving with stops and restarts, like a person at the keyboard: falls per minute, what caused them and how the feet stood before the start.
  python tests/test_drive.py build/a/policy.dll [...] [--n 16]      (90 s per run, 3 drive variants)"""
import pathlib, sys
from concurrent.futures import ProcessPoolExecutor
R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "tests")]
import numpy as np
import test_wsadqe as W
from nao.scenario import drive, velocity

def job(a):
    dll, m, seed = a; W.LATE = .06; K = drive(seed); W.KEYS = [(t, tuple(velocity(k))) for t, k in K]; W.PUSH = []; x = W.run((dll, m, "wsadqe", 0, 0, seed)); h = x[5]; f = x[4]; I = W.I; out = []
    for i, (t, k) in enumerate(K[1:-1], 1):                                   # state of the feet at every restart after a stop
        if K[i - 1][1] or not k or t >= h[-1, 0]: continue
        s = h[np.searchsorted(h[:, 0], t)]; y = s[I["yaw"]]; dx, dy = s[I["lx"]] - s[I["rx"]], s[I["ly"]] - s[I["ry"]]; lon = np.cos(y) * dx + np.sin(y) * dy; lat = -np.sin(y) * dx + np.cos(y) * dy
        out.append((lon, lat, s[I["sw"]], t - K[i - 1][0], f is not None and t < f < t + 5, k))
    kf = [(t, k) for t, k in K if f is not None and t <= f]; return m, f, h[-1, 0], (kf[-1][1], round(f - kf[-1][0], 1), kf[-2][1]) if f is not None else None, out


def main():
    a = sys.argv[1:]; n = 16
    if "--n" in a: i = a.index("--n"); n = int(a[i + 1]); del a[i:i + 2]
    for dll in a:
        with ProcessPoolExecutor(12) as ex: res = list(ex.map(job, [(dll, m, s) for m in W.MOD for s in range(n)]))
        print("==", dll)
        for m in W.MOD:
            r = [x for x in res if x[0] == m]; f = [x for x in r if x[1] is not None]; print("  %-9s falls %d/%d, one per %.0f s of driving | key, s after the key, previous key: %s" % (m, len(f), n, sum(x[2] for x in r) / max(1, len(f)), [x[3] for x in f][:9]))
        o = [y for x in res for y in x[4]]; b = np.array([y[4] for y in o]); lon, lat, sw, w = (np.array([y[i] for y in o], float) for i in range(4)); print("  restarts %d, falls within 5 s: %d" % (len(o), b.sum()))
        for name, c in (("feet level (< 1 cm)", abs(lon) < .01), ("staggered 1-2 cm", (abs(lon) >= .01) & (abs(lon) < .02)), ("staggered > 2 cm", abs(lon) >= .02), ("stop < 2 s", w < 2), ("stop > 2 s", w >= 2), ("frozen pose (sw > .5)", sw > .5)):
            print("    %-22s falls %3d of %3d = %.1f%%" % (name, b[c].sum(), c.sum(), 100 * b[c].mean() if c.any() else 0))


if __name__ == "__main__": main()
