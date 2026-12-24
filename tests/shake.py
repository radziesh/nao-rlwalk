"""Shaking of the ankles by frequency band, for commands and encoders: walking, turning, standing.
  python tests/shake.py [build/a/policy.dll ...]      (Webots: the last results in build/webots/tests)"""
import json, pathlib, sys
R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "tests")]
import numpy as np
from nao import scenario as S

BAND = ((3, 6), (6, 12), (12, 25)); SEG = {"walk W": (4, 7), "turn Q": (9.5, 12), "stand": (0.5, 3), "calm": (37, 40)}


def bands(x, hz):
    x = np.asarray(x, float); x = x - np.polyval(np.polyfit(np.arange(len(x)), x, 1), np.arange(len(x))); f = np.fft.rfftfreq(len(x), 1 / hz); X = np.abs(np.fft.rfft(x * np.hanning(len(x)))) ** 2 * 2 / len(x) ** 2 / .375
    return [float(np.sqrt(X[(f >= a) & (f < b)].sum())) for a, b in BAND]


def show(name, t, cmd, enc, gy):
    print("==", name, "   RMS in bands %s Hz" % (BAND,))
    for k, (a, b) in SEG.items():
        w = (t > a) & (t < b)
        if w.sum() < 60: continue
        F = lambda v: " ".join("%5.2f" % q for q in v)
        c = np.mean([bands(cmd[w, i], 100) for i in range(2)], 0); e = np.mean([bands(enc[w, i], 100) for i in range(2)], 0); u = cmd[w][::2]; rev = np.mean([np.sum(np.diff(np.sign(np.diff(u[:, i]))) != 0) / (b - a) for i in range(2)])
        print("  %-7s command %s deg | encoder %s deg | torso rate %s deg/s | command reversals %.1f/s" % (k, F(c), F(e), F(bands(gy[w], 100)), rev))


def maze(t, cmd, enc, gy):
    """Shaking while being steered: mean over all driving segments of the maze scenario (3-12 Hz) and the worst segment."""
    o = []
    for (a, k), (b, _) in zip(S.MAZE, S.MAZE[1:]):
        w = (t > a + .3) & (t < b)
        if k and w.sum() > 100: c = [bands(cmd[w, i], 100) for i in range(2)]; e = [bands(enc[w, i], 100) for i in range(2)]; r = lambda x: float(np.sqrt(np.mean([y[0] ** 2 + y[1] ** 2 for y in x]))); u = cmd[w][::2]; o.append((r(c), r(e), r([bands(gy[w], 100)]), np.mean([np.sum(np.diff(np.sign(np.diff(u[:, i]))) != 0) / (b - a - .3) for i in range(2)]), k))
    if o: x = np.array([y[:4] for y in o]); j = int(np.argmax(x[:, 1])); print("   shaking 3-12 Hz: command %.2f deg, ankle %.2f deg, torso %.1f deg/s, command reversals %.1f/s | worst: %s ankle %.2f deg" % (*x.mean(0), o[j][4], x[j, 1]))


def main():
    for dll in sys.argv[1:]:
        import test_wsadqe as W; g = lambda *k: h[:, [W.I[x] for x in k]]
        for m in ("full", "resonance"): h = W.run((dll, m, "wsadqe", 0, 0, 0))[5]; show(f"MuJoCo {m} {pathlib.Path(dll).parent.name}", h[:, 0], g("cLAP", "cRAP"), g("LAP", "RAP"), h[:, W.I["gy"]])
        k0, p0 = W.KEYS, W.PUSH; W.KEYS, W.PUSH = [(t, tuple(S.velocity(k))) for t, k in S.MAZE], []
        for m in W.MOD: x = W.run((dll, m, "wsadqe", 0, 0, 0)); h = x[5]; print("== maze MuJoCo", m, "FALLS %.1f s" % x[4] if x[4] else "ok"); maze(h[:, 0], g("cLAP", "cRAP"), g("LAP", "RAP"), h[:, W.I["gy"]])
        W.KEYS, W.PUSH = k0, p0
    for f in sorted((R / "build/webots/tests").glob("*flat*--test.json")): H = json.loads(f.read_text())["H"]; h = np.array([r[:-1] for r in H]); show("Webots " + f.stem, h[:, 0], h[:, 5:7], h[:, 7:9], h[:, 4])


if __name__ == "__main__": main()
