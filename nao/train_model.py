"""Training model (mujoco-warp) from nao_v5.xml: no meshes, head and ElbowYaw welded, foot = 6 spheres,
each on its own plane tangent to the terrain (plane poses are computed in env.py)."""
import xml.etree.ElementTree as E
import numpy as np, mujoco
from .config import *
NPT, NEAR = 6, .008


def build():
    r = E.parse(XML).getroot(); par = {c: p for p in r.iter() for c in p}
    for g in list(r.iter("geom")):
        if g.get("type") == "mesh" or g.get("name") == "floor": par[g].remove(g)
    r.remove(r.find("asset")); r.remove(r.find("actuator")); r.find("compiler").attrib.pop("meshdir")
    for b in list(r.iter("body")):
        for j in b.findall("joint"):
            if j.get("name") in FIXED:
                ax = np.array([float(x) for x in j.get("axis").split()]); q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, ax, FIXED[j.get("name")]); b.set("quat", " ".join("%.8f" % x for x in q)); b.remove(j)
            elif "Shoulder" in j.get("name") or "Elbow" in j.get("name"): j.set("frictionloss", "0")
            elif "Sole" in j.get("name") or "Flex" in j.get("name"): j.attrib.pop("range")
        for g in list(b.findall("geom")):
            n = g.get("name")
            if n.endswith("_foot"):
                p, s = [np.array([float(x) for x in g.get(k).split()]) for k in ("pos", "size")]; b.remove(g); k = 0
                for x in (-1, 0, 1):
                    for y in (-1, 1):
                        E.SubElement(b, "geom", name="%s_pt%d" % (n[0], k), type="sphere", size=".006", mass="0", pos="%.5f %.5f %.5f" % (p[0] + x * (s[0] - .003), p[1] + y * (s[1] - .003), p[2] - s[2] + .006)); k += 1
                E.SubElement(b, "geom", name=n[0] + "_fcap", type="capsule", mass="0", size=".030", contype="4", conaffinity="4", margin=str(NEAR), gap=str(NEAR), fromto="%.4f %.4f %.4f %.4f %.4f %.4f" % (p[0] - .045, p[1], p[2] + .02, p[0] + .045, p[1], p[2] + .02))
                E.SubElement(b, "site", name=n[0].upper() + "_sole", pos="%.5f %.5f %.5f" % (p[0], p[1], p[2] - s[2]))
            else: g.set("margin", str(NEAR)); g.set("gap", str(NEAR))
    wb, con = r.find("worldbody"), r.find("contact")
    for x in "LR":                                      # the foot capsule only serves collisions with the OTHER leg
        for b in ("Tibia", "Thigh"): E.SubElement(con, "exclude", body1=x.lower() + "_flex", body2=x + b)
    for i in range(2 * NPT):
        E.SubElement(wb, "geom", name="tan%d" % i, type="plane", size="1 1 .1")
        E.SubElement(con, "pair", geom1="tan%d" % i, geom2="%s_pt%d" % ("lr"[i // NPT], i % NPT), condim="3", solref=".013 1", friction=".8 .8 .005 .0001 .0001")
    for a, b in (("LThigh", "LFoot"), ):
        pass
    sites = [s.get("name") for s in r.iter("site")]; se = E.SubElement(r, "sensor")
    E.SubElement(se, "gyro", site="Gyrometer"); E.SubElement(se, "accelerometer", site="Accelerometer")
    for s in "LR": E.SubElement(se, "force", site=s + "_sole")
    ac = E.SubElement(r, "actuator")
    for a in ACT: E.SubElement(ac, "motor", name=a, joint=joint_of(a))
    o = r.find("option"); o.set("iterations", "8"); o.set("ls_iterations", "10")
    return mujoco.MjModel.from_xml_string(E.tostring(r, encoding="unicode"))


if __name__ == "__main__":
    m = build(); print("nq %d nv %d ngeom %d npair %d mass %.3f" % (m.nq, m.nv, m.ngeom, m.npair, m.body_mass.sum())); print([m.geom(i).name for i in range(m.ngeom) if m.geom_contype[i] == 4])
