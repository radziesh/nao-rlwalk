"""Headless Webots tests, the same scenario as tests/test_wsadqe.py (WSADQE + light pushes).
  python tests/test_webots.py step                      # response of the Webots model to an ankle step vs the reference simulation
  python tests/test_webots.py nao_flat nao_resonance    # controller with the same C++ code as the robot
  python tests/test_webots.py nao_flat_naoqi            # real NAOqi 2.1.4 + RLWalk module (real time, about 1.5 min)
  python tests/test_webots.py nao_flat --drive 1 2 3    # random driving with stops and restarts, one 90 s run per seed
  python tests/test_webots.py nao_ramp15 --compare build/a/core.dll build/b/core.dll    # 6 runs per policy and world
Options: --film DIR FROM TO (pictures of the 3D view every 40 ms), --maze (calm steering as through a maze instead of the WSADQE test), --plot file.png, --delay MS (extra motor delay in *_naoqi worlds). *_naoqi worlds run one at a time (shared ports)."""
import itertools, json, os, pathlib, subprocess, sys
from concurrent.futures import ThreadPoolExecutor

R = pathlib.Path(__file__).resolve().parent.parent; sys.path[:0] = [str(R), str(R / "tests")]
import numpy as np
from nao import scenario as S

EXE = pathlib.Path(os.environ.get("WEBOTS_HOME", r"C:\Program Files\Webots")) / "msys64/ucrt64/bin/webots.exe"
COLS = "t roll pitch gx gy cL cR qL qR x y yaw FL FR".split(); OUT = R / "build/webots/tests"; OUT.mkdir(parents=True, exist_ok=True); EXTRA = ""


def webots(world, flag, port, limit=240, name=None, extra=""):
    """Runs a copy of the world with an added argument; returns (json result or None, console)."""
    name = name or world + flag; out = OUT / f"{name}.json"; out.unlink(missing_ok=True); t = R / f"webots/worlds/_test_{name}.wbt"
    s = (R / f"webots/worlds/{world}.wbt").read_text(encoding="utf8"); assert "controllerArgs [" in s
    t.write_text(s.replace("controllerArgs [", f'controllerArgs [ {EXTRA}{extra}"{flag}" "{out.as_posix()}"', 1), encoding="utf8"); nq = world.endswith("_naoqi")
    env = dict(os.environ, WEBOTS_HOME=str(EXE.parents[3]), PATH=f"{EXE.parent};{EXE.parents[2] / 'usr/bin'};" + os.environ["PATH"])
    cmd = [str(EXE), "--batch", "--mode=" + ("realtime" if nq else "fast"), "--stdout", "--stderr", f"--port={port}", str(t)]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf8", errors="replace", env=env)
    try: con = p.communicate(timeout=limit)[0]
    except subprocess.TimeoutExpired: subprocess.run(["taskkill", "/T", "/F", "/PID", str(p.pid)], capture_output=True); con = p.communicate()[0] + "\nTIMEOUT"
    finally: t.unlink(missing_ok=True)
    for f in t.parent.glob(f".{t.stem}*"): f.unlink()                          # window settings Webots saved for the copy
    return (json.loads(out.read_text()) if out.exists() else None), con


def step_test():
    from nao.config import DEFAULT, ROOT
    from nao.robot_sim import NOM, Sim
    with ThreadPoolExecutor(2) as ex: res = list(ex.map(lambda a: webots(*a), [("nao_flat", "--step", 1311), ("nao_resonance", "--step", 1312)]))
    for (h, con), f in zip(res, ("drive", "drive_resonance")):
        if h is None: print(f, "NO RESULT\n", con[-1500:]); continue
        h = np.array(h); s = Sim({**NOM, **json.loads((ROOT / f"nao/{f}.json").read_text()), "tilt": 0}, DEFAULT); K = []; prev = DEFAULT.copy()
        for i in range(350):
            q = DEFAULT.copy(); q[[4, 9]] += np.radians(2) * (i >= 200)
            for k in range(4): s.step(prev + (q - prev) * (k + 1) / 4); K.append([np.degrees(s.gyro[1]), np.degrees(s.tilt()[1]), np.degrees(s.q[4])])
            prev = q
        K = np.array(K); a, b = h[800:1200, 1], K[800:1200, 0]
        c = max((np.corrcoef(a[:240], np.roll(b, d)[:240])[0, 1], d) for d in range(0, 8))
        print(f"{f:15s} gyro after the step: Webots max {abs(a).max():.0f} deg/s, reference {abs(b).max():.0f}; correlation {c[0]:.2f} (shift {c[1] * 5} ms); final pitch {h[-1, 2]:.2f} / {K[-1, 1]:.2f} deg")
        print("   Webots every 60 ms:", a[:240:12].round(0).tolist(), "\n   reference         :", b[:240:12].round(0).tolist())


def driving(worlds, seeds):
    """Random driving with stops and restarts (nao/scenario.py: drive); prints what the robot was doing when it fell."""
    def one(q):
        i, (w, s) = q; d, con = webots(w, f"--scenario\" \"drive{s}\" \"--test", 1350 + i, name=f"{w}--drive{s}"); return w, s, d, con
    J = list(enumerate(itertools.product(worlds, seeds)))
    with ThreadPoolExecutor(1 if any(w.endswith("_naoqi") for w in worlds) else 5) as ex:
        for w, s, d, con in ex.map(one, J):
            if d is None: print(w, s, "NO RESULT", con[-800:]); continue
            H = d["H"]; f = next((r[0] for r in H if r[-1] != "RUN"), None); K = [k for k in S.drive(s) if f is None or k[0] <= f][-4:]
            print(f"{w:18s} drive{s}: " + ("ok" if f is None else f"FALLS at {f:.1f} s, last keys " + ", ".join(f"{k or 'stop'} at {t:.1f}" for t, k in K)) + (f" | NAOqi stalls {d['stalls']}" if d.get("stalls") else ""), flush=True)


def compare(cores, worlds, seeds):
    """The WSADQE test of several policies in the same worlds, repeated with different sensor noise (a single run is a matter of luck)."""
    J = [(c, w, d) for w in worlds for c in cores for d in seeds]
    def one(q):
        i, (c, w, d) = q; r = webots(w, "--test", 1370 + i, name=f"{w}--{pathlib.Path(c).parent.name}-{d}", extra=f'"--core" "{c}" "--seed" "{d}" ')[0]
        if r is None: return "no result"
        f = next((x[0] for x in r["H"] if x[-1] != "RUN"), None); return "ok" if f is None else f"{f:.1f}s"
    with ThreadPoolExecutor(5) as ex: R_ = dict(zip(J, ex.map(one, enumerate(J))))
    for w in worlds:
        for c in cores: r = [R_[c, w, d] for d in seeds]; print(f"{w:16s} {c:26s} falls {sum(x != 'ok' for x in r)}/{len(r)}: {' '.join(r)}")


def evaluate(sw, d, con):
    if d is None: print(f"== {sw}: NO RESULT\n{con[-2500:]}"); return None
    H = d["H"]; state = [r[-1] for r in H]; h = np.array([r[:-1] for r in H], float); I = {k: i for i, k in enumerate(COLS)}; t = h[:, 0] if len(h) else np.zeros(0)
    bad = next((r[0] for r in H if r[-1] != "RUN"), None); ok = bad is None and len(t) and t[-1] > S.KEYS[-1][0] - .5
    w = lambda a, b: h[(t > a) & (t < b)]
    if S.KEYS is S.MAZE:
        from shake import maze
        if sw.endswith("_naoqi") and ok: ok = bool(d["head"])
        print("== maze %-22s %s" % (sw, "ok" if ok else "STOPPED %s s: %s" % ("%.1f" % bad if bad else "?", d["why"][:160]))); maze(h[:, 0], h[:, 5:7], h[:, 7:9], h[:, 4]); return h
    rock = lambda a, b: np.std(w(a, b)[:, I["gy"]]) / 11.3 if len(w(a, b)) > 20 else np.nan
    def vx(a, b):
        x = w(a, b)
        if len(x) < 20: return np.nan
        y = x[:-1, I["yaw"]]; return float(np.sum(np.diff(x[:, I["x"]]) * np.cos(y) + np.diff(x[:, I["y"]]) * np.sin(y)) / (x[-1, 0] - x[0, 0]))
    def wz(a, b):
        x = w(a, b)
        if len(x) < 20: return np.nan
        y = np.unwrap(x[:, I["yaw"]]); return float((y[-1] - y[0]) / (x[-1, 0] - x[0, 0]))
    if sw.endswith("_naoqi") and ok: ok = bool(d["head"])
    print("== %-22s %s | W %+.2f S %+.2f m/s  Q %+.2f E %+.2f rad/s | rocking [deg]: walk %.2f turn %.2f stop %.2f after push %.2f calm %.2f" % (
        sw, "ok" if ok else "STOPPED %s s: %s" % ("%.1f" % bad if bad else "?", d["why"][:160]), vx(4, 7), vx(31, 33), wz(10, 12), wz(13, 15), rock(4, 7), rock(9, 15), rock(15.8, 17), rock(36, 37), rock(38.5, 40)))
    if sw.endswith("_naoqi"):
        c, q = w(3, 33)[:, I["cL"]], w(3, 33)[:, I["qL"]]
        if len(c) > 100: r = [np.corrcoef(c[:len(c) - k], q[k:])[0, 1] for k in range(12)]; print("   command from NAOqi -> ankle: %d ms (correlation %.3f)" % (10 * int(np.argmax(r)), max(r)))
        print("   real time x%.2f, bridge median/p99 %s ms, no response %d of %d, NAOqi stalls waited out (count, longest s, total s) %s, head touch releases the motors: %s\n   %s" % (d["real_time"], d["bridge_ms"], d["no_response"], len(H), d.get("stalls"), d["head"], d["why"]))
    return h


def main():
    global EXTRA
    a = [x for x in sys.argv[1:]]; plot_to = None
    if "--compare" in a: i = a.index("--compare"); return compare(a[i + 1:], a[:i], range(1, 7))
    if "--film" in a:                                                         # pictures of the 3D view: --film DIR FROM TO
        i = a.index("--film"); D = pathlib.Path(a[i + 1]).resolve(); D.mkdir(parents=True, exist_ok=True); EXTRA += f'"--film" "{D.as_posix()}" "--from" "{a[i + 2]}" "--to" "{a[i + 3]}" '; del a[i:i + 4]
    if "--delay" in a: i = a.index("--delay"); EXTRA += f'"--delay" "{a[i + 1]}" '; del a[i:i + 2]
    if "--plot" in a: i = a.index("--plot"); plot_to = a[i + 1]; del a[i:i + 2]
    if "--drive" in a: i = a.index("--drive"); return driving(a[:i], [int(x) for x in a[i + 1:]])
    if "--maze" in a: a.remove("--maze"); EXTRA += '"--scenario" "maze" '; S.KEYS, S.PUSH = S.MAZE, []
    if a == ["step"]: return step_test()
    zw, nq = [x for x in a if not x.endswith("_naoqi")], [x for x in a if x.endswith("_naoqi")]; res = {}
    with ThreadPoolExecutor(3) as ex:
        for s, r in zip(zw, ex.map(lambda q: webots(q[1], "--test", 1320 + q[0]), enumerate(zw))): res[s] = evaluate(s, *r)
    for s in nq: d, con = webots(s, "--test", 1340); res[s] = evaluate(s, d, con); (OUT / f"{s}.txt").write_text(con, encoding="utf8")
    res = {k: v for k, v in res.items() if v is not None and len(v)}
    if plot_to and res:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as pl
        f, ax = pl.subplots(len(res), 2, figsize=(18, 4 * len(res)), squeeze=False)
        for (s, h), x in zip(res.items(), ax):
            x[0].plot(h[:, 0], h[:, 1:3], label=["roll", "pitch"]); x[0].set_title(s); x[1].plot(h[:, 0], h[:, [5, 7]], label=["LAP command", "LAP"])
            for y in x: y.grid(); y.legend()
        pl.tight_layout(); pl.savefig(plot_to, dpi=60)


if __name__ == "__main__": main()
