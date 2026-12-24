# -*- coding: utf-8 -*-
"""Fake NAOqi (py2.7/3): DCM with a command queue, delayed joints. Scenarios: env FAKE=touch|fall|block|nofm"""
import os, time, atexit
SC = os.environ.get("FAKE", ""); T0 = time.time(); S = {"q": {}, "act": {}, "Q": {}, "hard": 1.0, "fm": True, "al": {}, "log": [], "tl": 0, "maxstep": 0.0}
ms = lambda: int((time.time() - T0) * 1000) + 5000
def upd():
    now = ms() // 10 * 10
    while S["tl"] < now:
        S["tl"] = max(S["tl"] + 10, now - 3000); t = S["tl"]
        for k, L in S["Q"].items():
            p = S["act"].get(k, 0.0)
            while L and L[0][0] <= t: p = L.pop(0)[1]
            if L and L[0][0] > t: p += (L[0][1] - p) * 10.0 / (L[0][0] - t + 10)
            S["maxstep"] = max(S["maxstep"], abs(p - S["act"].get(k, p))); S["act"][k] = p
            S["q"][k] = S["q"].get(k, p) + 0.35 * (p - S["q"].get(k, p))
class ALProxy(object):
    def __init__(self, n, ip, port): self.n = n
    def __getattr__(self, m):
        def f(*a):
            if m == "getTime": return ms() + (a[0] if a else 0)
            if m == "createAlias": S["al"][a[0][0]] = a[0][1]; return a[0]
            if m == "setAlias":
                al, how, fmt, _, T, V = a[0]; assert fmt == "time-separate" and len(V) == len(S["al"][al]) and all(len(v) == len(T) for v in V); upd()
                assert all(isinstance(x, int) for x in T)
                for k, v in zip(S["al"][al], V):
                    if "Hardness" in k: S["hard"] = v[0]; continue
                    k = k.split("/")[2]; L = S["Q"].setdefault(k, [])
                    if how == "ClearAll": del L[:]
                    L += list(zip(T, v)); L.sort()
                return
            if m == "getListData":
                upd(); r = []; el = (time.time() - T0)
                for k in a[0]:
                    j = k.split("/")[2] if k.count("/") > 2 else ""
                    if k == "DCM/Time": r.append(None)
                    elif k == "DCM/time": r.append(S["tl"])
                    elif "Position/Sensor" in k: r.append(S["q"].get(j, 0.0) + (0.5 if SC == "block" and el > 4 and "Knee" in j else 0))
                    elif "Position/Actuator" in k: r.append(S["act"].get(j, 0.0))
                    elif "Head/Touch/Middle" in k: r.append(1.0 if (SC == "touch" and el > 4) or (SC == "touchstandup" and 1 < el < 1.3) else 0.0)
                    elif "AngleY" in k: r.append(0.5 if SC == "fall" and el > 4 else 0.01)
                    elif "Temperature" in k: r.append(40.0)
                    else: r.append(0.0)
                return r
            S["log"].append(m)
            if m == "angleInterpolation" and SC == "touchstandup": time.sleep(2.5)
            if m == "angleInterpolation":
                for j, x in zip(a[0], a[1]): S["act"][j] = S["q"][j] = x
                S["act"]["RHipYawPitch"] = S["q"]["RHipYawPitch"] = a[1][0]
            if m == "setFallManagerEnabled":
                if SC == "nofm" and not a[0]: raise RuntimeError("not allowed")
                S["fm"] = a[0]
            if m == "getFallManagerEnabled": return S["fm"]
            if m == "getState": return "disabled"
            if m == "goToPosture": return True
            if m == "setStiffnesses": S["hard"] = 0.0
        return f
atexit.register(lambda: os.write(1, ("FAKE hard=%s fm=%s maxstep=%.4f end=%s\n" % (S["hard"], S["fm"], S["maxstep"], S["log"][-3:])).encode()))
