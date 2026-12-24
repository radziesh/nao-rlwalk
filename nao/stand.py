"""Symmetric standing pose: knees ~17 deg, HipYawPitch spreads the legs slightly, feet flat, torso vertical, CoM above the foot centres.
  python -m nao.stand  -> nao/stand.json"""
import json, numpy as np, mujoco
from scipy.optimize import least_squares
from .config import *
from .build_model import set_pose
HYP, KNEE, COMX = -.08, .30, .012            # CoM 1.2 cm in front of the ankle (the sole centre is forward)

def main():
    m = load_model(); d = mujoco.MjData(m); s = [m.geom("l_foot").id, m.geom("r_foot").id]
    def pose(x):
        q = DEFAULT.copy(); q[0] = HYP; q[3] = q[8] = KNEE; q[[2, 7]] = x[0]; q[[4, 9]] = x[1]; q[1], q[6] = x[2], -x[2]; q[5], q[10] = x[3], -x[3]; return q
    def res(x):
        set_pose(m, d, pose(x)); R = d.geom_xmat[s[0]].reshape(3, 3); a = (d.joint("LAnklePitch").xanchor + d.joint("RAnklePitch").xanchor) / 2
        return [R[2, 0] * 10, R[2, 1] * 10, (d.subtree_com[1][0] - a[0] - COMX) * 50, (d.geom_xpos[s[0]][1] - d.geom_xpos[s[1]][1] - .106) * 50]
    r = least_squares(res, [-.2, -.14, 0, 0]); q = pose(r.x); res(r.x); R = d.geom_xmat[s[0]].reshape(3, 3)
    print("residuals", np.round(r.fun, 4), "foot yaw %.1f deg, spacing %.3f m, torso z %.3f" % (np.degrees(np.arctan2(R[1, 0], R[0, 0])), d.geom_xpos[s[0]][1] - d.geom_xpos[s[1]][1], d.qpos[2]))
    print(dict(zip(ACT, q.round(3)))); (ROOT / "nao/stand.json").write_text(json.dumps([round(float(v), 5) for v in q]))
if __name__ == "__main__": main()
