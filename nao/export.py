"""model.pt -> weights header + DLL for tests.   python -m nao.export runs/x/model.pt [name]
Writes build/<name>/policy_weights.h and build/<name>/policy.dll (C code: robot/nao_policy.c)."""
import ctypes as ct
import shutil, subprocess, sys
import numpy as np
import torch
from . import config as C


def export(pt, name):
    ck = torch.load(pt, map_location="cpu", weights_only=True); hz, fwd, side = ck.get("gait", [1., 0., 0.]); ramp = ck.get("ramp", 1e-3)      # older policies: no slow start      # older policies: one step rate
    sd = {k: v.cpu().numpy() for k, v in ck["model"].items()}; out = C.ROOT / "build" / name; out.mkdir(parents=True, exist_ok=True); L = ["/* generated: python -m nao.export */"]
    arr = lambda n, a: L.append("static const float %s[%d] = {%s};" % (n, np.size(a), ",".join("%.9gf" % x if ("." in "%.9g" % x or "e" in "%.9g" % x) else "%.1ff" % x for x in np.ravel(a))))
    h = [sd["trunk.%d.weight" % i].shape[0] for i in (0, 2)] + [sd["trunk.4.weight"].shape[0]]
    for k, v in dict(NA=17, FRAME=C.FRAME, HIST=C.HIST, OBS=C.OBS, H1=h[0], H2=h[1], H3=h[2], QUIET=C.QUIET, HOMING=C.HOMING).items(): L.append("#define %s %d" % (k, v))
    for k, v in dict(S_GYRO=C.S_GYRO, S_QD=C.S_QD, S_CUR=C.S_CUR, LEG_GAP=C.LEG_GAP, ARM_GAP=C.ARM_GAP, TURN_SLOW=C.TURN_SLOW, GAIT_HZ=hz, GAIT_FWD=fwd, GAIT_SIDE=side, RAMP=ramp, Q_W=C.Q_W, Q_A=C.Q_A, HYP_STAND=C.HYP_STAND, SW_UP=C.SW_UP, SW_DOWN=C.SW_DOWN).items(): L.append("#define %s (%.7ff)" % (k, v))
    for k, v in dict(Q0=C.DEFAULT, A_SCALE=C.ACTION_SCALE, Q_LO=C.LO, Q_HI=C.HI, CMD_LO=C.CMD_LO, CMD_HI=C.CMD_HI, CMD_SLEW=C.CMD_SLEW, S_CMD=C.S_CMD, M_SGN=C.MIRROR_SGN, OBS_MEAN=sd["on.mean"], OBS_ISTD=1 / (np.sqrt(sd["on.var"]) + .02)).items(): arr(k, v)
    L.append("static const int M_IDX[17] = {%s};" % ",".join(map(str, C.MIRROR_IDX)))
    if ck.get("sym"):                                                  # the network is evaluated on the mirrored observation as well
        from .ppo import mirror_tables
        oi, os_, _, _ = mirror_tables("cpu"); L.append("#define SYM 1"); L.append("static const int O_IDX[%d] = {%s};" % (len(oi), ",".join(map(str, oi.tolist())))); arr("O_SGN", os_.numpy())
    for i, k in enumerate(("trunk.0", "trunk.2", "trunk.4", "head")): arr("W%d" % i, sd[k + ".weight"]); arr("B%d" % i, sd[k + ".bias"])
    (out / "policy_weights.h").write_text("\n".join(L) + "\n"); shutil.copy(C.ROOT / "robot/nao_policy.c", out / "nao_policy.c"); dll = out / "policy.dll"
    subprocess.check_call([sys.executable, "-m", "ziglang", "cc", "-O3", "-std=gnu99", "-shared", str(out / "nao_policy.c"), "-o", str(dll)]); return dll


class CPolicy:
    """nao_policy.c through ctypes; every instance loads its own copy of the DLL."""
    def __init__(self, dll): self.L = ct.CDLL(str(dll)); self.o = (ct.c_float * 17)(); self.L.nao_reset()
    def reset(self): self.L.nao_reset()
    def step(self, raw, goal):
        r = np.asarray(raw, np.float32); g = np.asarray(goal, np.float32); p = ct.POINTER(ct.c_float)
        return self.L.nao_step(r.ctypes.data_as(p), g.ctypes.data_as(p), self.o), np.array(self.o)
    def debug(self): b = (ct.c_float * 4)(); self.L.nao_debug(b); return np.array(b)


if __name__ == "__main__": print(export(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "test"))
