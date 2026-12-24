"""NAO V5 URDF (nao_robot-master) + V50 meshes from Choregraphe -> nao/nao_v5.xml.   python -m nao.build_model"""
import xml.etree.ElementTree as E
import numpy as np
import mujoco
from .config import ROOT, XML, LEGS, ACT, DEFAULT, FIXED, joint_of, motor

URDF = ROOT / "nao_robot-master/nao_description/urdf/naoV50_generated_urdf/nao.urdf"
MESH = {"LWristYaw": "WristYaw", "RWristYaw": "WristYaw"}
WELD = ("Hand", "Wrist", "Finger", "Thumb")         # hand always closed -> part of the forearm
vec = lambda s: [float(x) for x in s.split()]
fmt = lambda v: " ".join("%.7g" % x for x in np.atleast_1d(v))


def capsule(V, axis, shrink=.80):
    """Capsule along an axis enclosing most of the mesh (self-collision)."""
    o = [i for i in range(3) if i != axis]; lo, hi = np.quantile(V, .03, 0), np.quantile(V, .97, 0)
    c = (lo + hi) / 2; r = shrink * max(hi[o] - lo[o]) / 2; h = max((hi - lo)[axis] / 2 - r, .003)
    a, b = c.copy(), c.copy(); a[axis] -= h; b[axis] += h
    return np.r_[a, b], r


def main():
    from .meshes import OUT
    def verts(n):
        b = (OUT / (n + ".stl")).read_bytes()
        return np.frombuffer(b, np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), offset=84)["v"].reshape(-1, 3)
    u = E.parse(URDF).getroot(); links = {l.get("name"): l for l in u.findall("link")}; kids = {}
    for j in u.findall("joint"): kids.setdefault(j.find("parent").get("link"), []).append(j)
    root = E.Element("mujoco", model="nao_v5")
    E.SubElement(root, "compiler", angle="radian", meshdir="../assets", autolimits="true", fusestatic="false")
    E.SubElement(root, "option", timestep="0.005", integrator="implicitfast", iterations="6", ls_iterations="12", cone="pyramidal")
    d = E.SubElement(root, "default"); E.SubElement(d, "geom", contype="0", conaffinity="0")
    asset = E.SubElement(root, "asset"); wb = E.SubElement(root, "worldbody"); used = set()
    E.SubElement(wb, "geom", name="floor", type="plane", size="20 20 .1", contype="1", conaffinity="2", friction="0.8 .005 .0001", rgba=".6 .7 .6 1")
    E.SubElement(wb, "light", pos="0 0 3")

    def add(parent, link, pos, rpy, joint):
        b = E.SubElement(parent, "body", name=link, pos=fmt(pos))
        if np.any(rpy):
            q = np.zeros(4); mujoco.mju_euler2Quat(q, np.array(rpy, float), "XYZ"); b.set("quat", fmt(q))
        if joint == "free": E.SubElement(b, "freejoint", name="root")
        elif joint is not None:
            n, li = joint.get("name"), joint.find("limit")
            E.SubElement(b, "joint", name=n, axis=joint.find("axis").get("xyz"), range="%s %s" % (li.get("lower"), li.get("upper")),
                         armature=".008" if n[1:] in {a[1:] for a in LEGS} | {"HipYawPitch", "LHipYawPitch"[1:]} else ".004", damping="0", frictionloss=".05")
            if n.endswith("HipPitch"): E.SubElement(b, "joint", name=n[0] + "HipFlex", axis="0 1 0", stiffness="300", damping="1", armature=".003", range="-.2 .2")
        l = links[link]; i = l.find("inertial")
        if i is not None and float(i.find("mass").get("value")) > 0:
            o, I = i.find("origin"), i.find("inertia"); m = float(i.find("mass").get("value"))
            full = [max(float(I.get(k)), 1e-7) for k in ("ixx", "iyy", "izz")] + [float(I.get(k)) for k in ("ixy", "ixz", "iyz")]
            M = np.diag(full[:3]); M[0, 1] = M[1, 0] = full[3]; M[0, 2] = M[2, 0] = full[4]; M[1, 2] = M[2, 1] = full[5]
            w = np.linalg.eigvalsh(M)
            if w[0] <= 0 or w[0] + w[1] < w[2]: full = [max(full[:3])] * 3 + [0, 0, 0]
            E.SubElement(b, "inertial", pos=o.get("xyz") if o is not None else "0 0 0", mass="%g" % m, fullinertia=fmt(full))
        for me in l.findall("visual//mesh"):
            n = me.get("filename").split("/")[-1].rsplit(".", 1)[0]; n = MESH.get(n, n)
            if not (OUT / (n + ".stl")).exists(): continue
            if n not in used: used.add(n); E.SubElement(asset, "mesh", name=n, file=n + ".stl")
            E.SubElement(b, "geom", type="mesh", mesh=n, group="2", mass="0", rgba=".9 .9 .92 1")
            V = verts(n); s = n[0].lower()
            if n.endswith("AnkleRoll"):
                z = V[:, 2].min(); sole = V[V[:, 2] < z + .006]; a, c = sole.min(0), sole.max(0)
                # sole on spring hinges: compliance of foot and gearbox BEHIND the encoder
                sb = E.SubElement(b, "body", name=s + "_flex"); E.SubElement(sb, "inertial", pos="0 0 %g" % z, mass=".001", diaginertia="1e-6 1e-6 1e-6")
                for nm, ax in (("Pitch", "0 1 0"), ("Roll", "1 0 0")):
                    E.SubElement(sb, "joint", name=s.upper() + "Sole" + nm, axis=ax, stiffness="200", damping="1", armature=".003", range="-.2 .2")
                E.SubElement(sb, "geom", name=s + "_foot", type="box", pos=fmt([(a[0] + c[0]) / 2, (a[1] + c[1]) / 2, z + .008]),
                             size=fmt([(c[0] - a[0]) / 2 - .003, (c[1] - a[1]) / 2 - .003, .008]), contype="2", conaffinity="3", group="3", mass="0", friction="0.8 .005 .0001")
            elif any(n.endswith(x) for x in ("HipPitch", "KneePitch", "ShoulderRoll", "ElbowRoll", "WristYaw")):
                ft, r = capsule(V, 2 if "Hip" in n or "Knee" in n else 0)
                E.SubElement(b, "geom", name="%s_%s" % (link, "cap"), type="capsule", fromto=fmt(ft), size=fmt(r), contype="4", conaffinity="4", group="3", mass="0")
        for j in kids.get(link, []):
            c = j.find("child").get("link"); n = j.get("name"); o = j.find("origin")
            p, rp = (vec(o.get("xyz", "0 0 0")), vec(o.get("rpy", "0 0 0"))) if o is not None else ([0] * 3, [0] * 3)
            if n.endswith("sensor_fixedjoint"):
                if "FSR" in n or "Accel" in n or "Gyro" in n: E.SubElement(b, "site", name=n.replace("_sensor_fixedjoint", ""), pos=fmt(p), size=".004")
            elif c != link: add(b, c, p, rp, None if j.get("type") == "fixed" or any(x in n for x in WELD) else j)

    # the URDF tree may start at base_link; the torso is the free body
    child = {j.find("child").get("link") for j in u.findall("joint")}; top = [l for l in links if l not in child][0]
    add(wb, top, [0, 0, .33], [0, 0, 0], "free")
    con = E.SubElement(root, "contact"); m0 = {b.get("name"): b for b in root.iter("body")}
    for s in "LR":
        for a, b in ((s + "Thigh", s + "Tibia"), (s + "Bicep", s + "ForeArm"), (s + "Bicep", s.lower() + "_wrist"), (s + "ForeArm", s.lower() + "_wrist")):
            if a in m0 and b in m0: E.SubElement(con, "exclude", body1=a, body2=b)
    eq = E.SubElement(root, "equality")
    E.SubElement(eq, "joint", joint1="RHipYawPitch", joint2="LHipYawPitch", polycoef="0 1 0 0 0", solref=".01 1")
    ac = E.SubElement(root, "actuator")
    for a in ACT:
        t = motor(a)[0]; E.SubElement(ac, "motor", name=a, joint=joint_of(a), ctrlrange="%g %g" % (-t, t))
    for j, q in FIXED.items(): E.SubElement(ac, "position", name=j, joint=j, kp="12", kv=".3", ctrlrange="-2 2")
    E.indent(root); E.ElementTree(root).write(XML, encoding="utf-8")
    m = mujoco.MjModel.from_xml_path(str(XML)); D = mujoco.MjData(m); set_pose(m, D); g = m.geom("l_foot").id
    print("mass %.3f nq %d nv %d nu %d  torso z %.4f" % (m.body_mass.sum(), m.nq, m.nv, m.nu, D.qpos[2]))
    print("CoM - ankle x %.4f m, CoM height %.3f; foot %s" % (D.subtree_com[1][0] - D.joint("LAnklePitch").xanchor[0], D.subtree_com[1][2], 2 * m.geom_size[g]))
    print("self-contacts in the pose:", [(m.geom(c.geom1).name, m.geom(c.geom2).name) for c in D.contact if "floor" not in (m.geom(c.geom1).name, m.geom(c.geom2).name)])
    print("joints:", [m.joint(i).name for i in range(m.njnt)])


def set_pose(m, d, q=None):
    """Pose of 17 joints + fixed ones, feet at z=0."""
    q = DEFAULT if q is None else q
    d.qpos[:] = m.qpos0; d.qvel[:] = 0
    for a, x in zip(ACT, q): d.joint(joint_of(a)).qpos = x
    d.joint("RHipYawPitch").qpos = q[0]
    for j, x in FIXED.items(): d.joint(j).qpos = x; d.actuator(j).ctrl = x
    mujoco.mj_forward(m, d); g = m.geom("l_foot").id
    pts = [d.geom_xpos[g][2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ m.geom_size[g]]
    d.qpos[2] -= pts[0]; mujoco.mj_forward(m, d)


if __name__ == "__main__": main()
