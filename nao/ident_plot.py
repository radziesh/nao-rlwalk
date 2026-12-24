"""Robot vs simulation for the identification windows.  python -m nao.ident_plot file.png [drive.json]"""
import sys, json
from concurrent.futures import ProcessPoolExecutor
from .ident_stand import *
from .ident_stand import _W
P_ = json.loads(pathlib.Path(sys.argv[2] if len(sys.argv) > 2 else ROOT / "nao/drive.json").read_text())
def one(i): return simulate({**NOM, **P_}, _W[i])
if __name__ == "__main__":
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as pl
    prep()
    with ProcessPoolExecutor(9, initializer=prep) as ex: O = list(ex.map(one, range(len(_W))))
    f, ax = pl.subplots(len(_W), 2, figsize=(19, 3 * len(_W)))
    for w, o, a in zip(_W, O, ax):
        t, Y, ch = w[4], np.degrees(w[5]), w[6]; o = np.degrees(o); j = list(P.segments(w[0])[1][w[1][0]][2])[0]
        if ch[1].startswith("q_"): j = ACT.index(ch[1][2:])
        a[0].plot(t, Y[:, 0], "k", label="robot " + ch[0]); a[0].plot(t, o[:, 0], "r", lw=.9, label="sim"); a[0].set_title("%s %s" % w[:2]); a[0].legend()
        a[1].plot(w[2], np.degrees(w[3][:, j]), "c", lw=.7, label="command"); a[1].set_xlim(t[0], t[-1])
        for k, c, c2 in ((1, "k", "r"), (2, "gray", "orange")): a[1].plot(t, Y[:, k], c, label="robot " + ch[k]); a[1].plot(t, o[:, k], c2, lw=.9, label="sim")
        a[1].legend(fontsize=6)
        print("%-7s %-12s" % (w[0], w[1]), " ".join("%s robot %.2f sim %.2f |" % (c, y, z) for c, y, z in zip(ch, Y.std(0), o.std(0))))
    pl.tight_layout(); pl.savefig(sys.argv[1], dpi=50)
