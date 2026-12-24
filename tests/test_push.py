"""Compares policies: falls and steps after pushes while standing (8 directions, 3 seeds), falls after pushes while walking, speed / rocking of steady walking.
  python tests/test_push.py build/a/policy.dll [build/b/policy.dll ...] [--walk]      (--walk: only the pushes while walking)"""
import pathlib, sys
from concurrent.futures import ProcessPoolExecutor
R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "tests")]
import numpy as np
import test_wsadqe as W
from nao.scenario import velocity

DIR = np.arange(8) * np.pi / 4; NAMES = "front FL left BL back BR right FR".split(); IMP = (1., 2., 2.5, 3., 3.5, 4.)
SPEED = {"W": (.30, 0, 0), "S": (-.12, 0, 0), "A": (0, .10, 0), "D": (0, -.10, 0), "slow W": (.15, 0, 0)}


def job(a):
    if a[2] == "push": return a, W.run(a)
    if a[2] == "wpush":                                                     # the gait phase at the push differs between seeds
        W.KEYS = [(0, (0, 0, 0)), (3, tuple(velocity(a[6]))), (10, (0, 0, 0))]; W.PUSH = [(6 + .17 * a[5], a[3], a[4])]; return a, W.run((a[0], a[1], "wsadqe", 0, 0, a[5]))
    W.KEYS = [(0, (0, 0, 0)), (3, SPEED[a[3]]), (11, (0, 0, 0))]; W.PUSH = []; return a, W.run((a[0], a[1], "wsadqe", 0, 0, a[5]))


def stepped(h):
    h = h[h[:, 0] > 4]; air = np.minimum(h[:, W.I["FL"]], h[:, W.I["FR"]]) < .1; return int(np.sum(np.diff(air.astype(int)) == 1))


def main():
    for dll in [x for x in sys.argv[1:] if x != "--walk"]:
        J = [(dll, m, "wpush", j, t, s, k) for m in ("full", "resonance") for j in (1., 2., 3.) for k in ("W", "WE", "E", "S", "D") for t in DIR[::2] for s in range(4)]
        with ProcessPoolExecutor(10) as ex: res = list(ex.map(job, J, chunksize=4))
        print("==", dll, "- pushes while walking")
        for m in ("full", "resonance"):
            for j in (1., 2., 3.):
                r = [(a, x[4] is not None) for a, x in res if a[1] == m and a[3] == j]; n = lambda f: sum(b for a, b in r if f(a))
                print("  %-9s %.0f Ns: falls %2d/80 | by key %s | by direction %s" % (m, j, n(lambda a: 1), " ".join("%s:%d/16" % (k, n(lambda a: a[6] == k)) for k in ("W", "WE", "E", "S", "D")), " ".join("%s:%d/20" % (q, n(lambda a: a[4] == t)) for q, t in zip(NAMES[::2], DIR[::2]))))
        if "--walk" in sys.argv: continue
        J = [(dll, m, "push", j, t, s) for m in ("full", "resonance") for j in IMP for t in DIR for s in range(3)] + [(dll, m, "walk", k, 0, s) for m in W.MOD for k in SPEED for s in range(2)]
        with ProcessPoolExecutor(12) as ex: res = list(ex.map(job, J, chunksize=4))
        print("==", dll)
        for m in ("full", "resonance"):
            for j in IMP:
                r = [x for a, x in res if a[2] == "push" and a[1] == m and a[3] == j]; f = [sum(x[4] is not None for x in r if abs(x[3] - t) < 1e-9) for t in DIR]; ok = [stepped(x[5]) for x in r if x[4] is None]
                print("  %-9s %.1f Ns: falls %2d/24  %s | no step %d, mean steps %.1f" % (m, j, sum(f), " ".join(f"{n}:{k}" for n, k in zip(NAMES, f) if k), sum(k == 0 for k in ok), np.mean(ok) if ok else np.nan))
        for m in W.MOD:
            o = []
            for k, c in SPEED.items():
                v, g, bad = [], [], 0
                for a, x in res:
                    if a[1:4] != (m, "walk", k): continue
                    h = x[5]; h = h[(h[:, 0] > 5) & (h[:, 0] < 11)]; bad += x[4] is not None
                    if len(h) < 100: continue
                    y = h[:-1, W.I["yaw"]]; dx, dy = np.diff(h[:, W.I["x"]]), np.diff(h[:, W.I["y"]]); T = h[-1, 0] - h[0, 0]
                    v.append(np.sum(dx * np.cos(y) + dy * np.sin(y)) / T if c[0] else np.sum(-dx * np.sin(y) + dy * np.cos(y)) / T); g.append(np.std(h[:, W.I["gy"]]) / 11.3)
                o.append("%s %+.2f/%+.2f rock %.1f%s" % (k, np.mean(v), c[0] or c[1], np.mean(g), " FALLS" if bad else ""))
            print("  %-9s %s" % (m, " | ".join(o)))


if __name__ == "__main__": main()
