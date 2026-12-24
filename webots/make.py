"""Creates protos/NaoRL_*.proto and worlds/*.wbt:  python webots/make.py

NaoRL = Nao V5 H25 from Webots R2027a + what the real robot has and the model lacks:
3-axis gyroscope, 4 pressure sensors per foot, collisions between its own limbs, motor damping and friction: legs from measurements (nao/drive*.json),
arms as in training, head, elbow yaw, wrists and fingers estimated (REST).
Every world has a version without NAOqi and one with NAOqi (*_naoqi)."""
import json, pathlib, random, sys
H = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(H.parent))
from nao import config as C

URL = "https://raw.githubusercontent.com/cyberbotics/webots/R2027a/projects/robots/softbank/nao/protos/"


# Damping [Nms/rad] and gearbox friction [Nm] of the joints that the policy only holds. Not measured: head and elbow yaw as the other arm joints
# (same motors, similar gears), the wrist scaled by the square of its gear ratio (50 instead of 150), fingers small enough to follow the hand motor.
REST = {"HeadYaw": (.8, .05), "HeadPitch": (.8, .05), "LElbowYaw": (.8, .05), "RElbowYaw": (.8, .05), "WristYaw": (.1, .03), "Phalanx": (.002, .002)}
RES = lambda j: "dampingConstant %g staticFriction %g" % REST[j]


def block(s, i):
    """End of the { } block that starts at the first brace after i."""
    n, k = 0, s.index("{", i)
    while True:
        n += (s[k] == "{") - (s[k] == "}"); k += 1
        if n == 0: return k


def once(s, a, b, at=0):
    i = s.index(a, at); return s[:i] + b + s[i + len(a):]


# Webots has no hidden joint compliance (kflex...), and the current shaky fit (low P gain, 90 ms lag) only holds together with it: in Webots
# the robot then shakes already while standing and falls. The Webots 'shaky' world therefore uses the first fit, which shakes like the real robot.
WEBOTS_FILE = {"full": "drive.json", "shaky": "drive_shaky_v1.json"}
def drive_params(name): return json.loads((H.parent / "nao" / WEBOTS_FILE.get(name, f"drive_{name}.json")).read_text())


def fetch():
    """The official Webots NAO protos (Cyberbotics, licensed for use with Webots) are downloaded into dl/ on the first run."""
    import urllib.request
    (H / "dl").mkdir(exist_ok=True)
    for f in ("Nao.proto", "NaoLeftWristH25Realistic.proto", "NaoRightWristH25Realistic.proto"):
        if not (H / "dl" / f).exists(): print("downloading", f); urllib.request.urlretrieve(URL + f, H / "dl" / f)


def hands():
    """Official hand models with joint resistance added."""
    for side in ("Left", "Right"):
        s = (H / f"dl/Nao{side}WristH25Realistic.proto").read_text(encoding="utf8").replace(f"PROTO Nao{side}WristH25Realistic", f"PROTO NaoRL_{side}Wrist")
        key = "jointParameters HingeJointParameters {"; a, *r = s.split(key); assert len(r) == 9
        s = a + "".join(f"{key} {RES('Phalanx' if k else 'WristYaw')}{x}" for k, x in enumerate(r)); (H / f"protos/NaoRL_{side}Wrist.proto").write_text(s, encoding="utf8", newline="\n")


def proto(name, out=None):
    p = drive_params(name)
    s = (H / "dl/Nao.proto").read_text(encoding="utf8")
    s = s.replace("PROTO Nao [", f"PROTO NaoRL_{name} [").replace('EXTERNPROTO "', f'EXTERNPROTO "{URL}').replace('"textures/', f'"{URL}textures/')
    s = s.replace(f"PROTO NaoRL_{name} [", f"PROTO NaoRL_{out or name} ["); s = once(s, 'version               "V5 (red)"            # Defines the Nao version.', 'version               "V5 (blue)"           # Defines the Nao version.'); s = once(s, "field SFBool                       selfCollision         FALSE", "field SFBool                       selfCollision         TRUE ")
    for side in ("Left", "Right"): s = s.replace(f"{URL}Nao{side}WristH25Realistic.proto", f"NaoRL_{side}Wrist.proto").replace(f"endPoint Nao{side}WristH25Realistic", f"endPoint NaoRL_{side}Wrist")
    for j in ("HeadYaw", "HeadPitch", "LElbowYaw", "RElbowYaw"):
        key = "jointParameters2 JointParameters {" if j == "HeadPitch" else "jointParameters HingeJointParameters {"; s = once(s, key, f"{key} {RES(j)}", s.index(f'name "{j}"'))
    i = s.index("DEF ACCELEROMETER"); s = once(s, "rotation 1 0 0 3.14159", "", i)
    i = s.index("DEF GYRO"); s = once(s, "zAxis FALSE", "", i)
    for n in C.ACT:
        for j in (("LHipYawPitch", "RHipYawPitch") if n == "HipYawPitch" else (n,)):
            rl = "Roll" in n or "Yaw" in n; pol = 2 if n == "HipYawPitch" else 1; leg = n in C.LEGS
            kd = (p["kd"] * (p["kd_r"] if rl else 1) if leg else .8) / pol
            fr = (p["fric"] + p["mu"] * 1. + .5 * p["fst"] if leg else .05) / pol               # mean friction: Webots has no velocity-dependent term
            i = s.index(f'name "{j}"')
            key = "jointParameters2 JointParameters {" if "ShoulderRoll" in j else "jointParameters HingeJointParameters {"
            e = s.index("\n", s.index("maxTorque", i)); s = s[:s.index("maxTorque", i)] + "maxTorque 60" + s[e:]   # the real limit is applied by the controller
            s = once(s, key, f"{key} dampingConstant {kd:.4f} staticFriction {fr:.4f}", i)
    for side, y in (("R", -0.007), ("L", 0.007)):
        i = s.index(f"DEF {side}Fsr TouchSensor"); e = block(s, i); pads = ""
        for n, dx, dy in (("FL", 1, 1), ("FR", 1, -1), ("RL", -1, 1), ("RR", -1, -1)):
            pads += (f'TouchSensor {{ translation {0.02 + dx * 0.03675:.5f} {y + dy * 0.02225:.5f} -0.041 name "{side}Fsr{n}" contactMaterial IS footContactMaterial '
                     f'boundingObject Box {{ size 0.0725 0.0435 0.01 }} physics Physics {{ density -1 mass 0.02014 }} type "force-3d" lookupTable [ ] }}\n')
        s = s[:i] + pads + s[e:]
    (H / f"protos/NaoRL_{out or name}.proto").write_text(s, encoding="utf8", newline="\n")


def box(name, x, y, z, sx, sy, sz, pitch=0.0, col="0.45 0.5 0.58", mat="default"):
    return (f'Solid {{ translation {x:.4f} {y:.4f} {z:.4f} rotation 0 1 0 {pitch:.5f} name "{name}" contactMaterial "{mat}" '
            f'children [ DEF S{name} Shape {{ appearance PBRAppearance {{ baseColor {col} roughness 1 metalness 0 }} geometry Box {{ size {sx:.4f} {sy:.4f} {sz:.4f} }} }} ] '
            f'boundingObject USE S{name} }}\n')


def contact(name):
    """Measured foot compliance (kflex, cflex) as a soft contact: 8 points at the front and back of the foot, 7.3 cm lever arm."""
    p, h, s = drive_params(name), .005, 8 * .073 ** 2; k, d = h * p["kflex"] / s, p["cflex"] / s
    return round(k / (k + d), 3), round(1 / (k + d), 4)


def world(name, info, objs, ctrl="nao_rl", drive="full", model=None):
    erp, cfm = contact(drive); args = f'  controllerArgs [ "--drive" "{drive}" ]\n'
    txt = f'''#VRML_SIM R2027a utf8

EXTERNPROTO "../protos/NaoRL_{model or drive}.proto"

WorldInfo {{
  info [ "{info}" ]
  title "NAO V5 - RL walking"
  basicTimeStep 5
  contactProperties [
    ContactProperties {{ material1 "NAO foot material" coulombFriction [ 0.75 ] bounce 0 softERP {erp} softCFM {cfm} }}
    ContactProperties {{ material1 "NAO foot material" material2 "carpet" coulombFriction [ 1.2 ] bounce 0 softERP {erp / 2:.3f} softCFM {cfm * 2} }}
    ContactProperties {{ material1 "NAO foot material" material2 "slippery" coulombFriction [ 0.25 ] bounce 0 softERP {erp} softCFM {cfm} }}
    ContactProperties {{ material1 "NAO material" coulombFriction [ 0.3 ] bounce 0 softCFM 0.0001 }}
    ContactProperties {{ material1 "NAO material" material2 "NAO material" coulombFriction [ 0.3 ] bounce 0 softCFM 0.0001 }}
    ContactProperties {{ material1 "NAO material" material2 "NAO foot material" coulombFriction [ 0.3 ] bounce 0 softCFM 0.0001 }}
    ContactProperties {{ material1 "NAO foot material" material2 "NAO foot material" coulombFriction [ 0.3 ] bounce 0 softCFM 0.0001 }}
  ]
}}
Viewpoint {{ orientation -0.17 0.05 0.98 2.55 position 2.2 1.5 1.0 follow "NAO" }}
Background {{ skyColor [ 0.7 0.8 0.9 ] luminosity 1 }}
DirectionalLight {{ direction -0.4 -0.5 -1 intensity 2 castShadows TRUE }}
Solid {{
  name "floor"
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.62 0.66 0.7 roughness 1 metalness 0 }} geometry Plane {{ size 30 30 }} }} ]
  boundingObject Plane {{ size 30 30 }}
}}
{objs}NaoRL_{model or drive} {{
  translation 0 0 0.336
  controller "{ctrl}"
{args}  supervisor TRUE
}}
'''
    (H / "worlds" / f"{name}.wbt").write_text(txt, encoding="utf8", newline="\n")


def ramp(deg, x0=0.5, L=1.5, w=5.0, y=0.0, pre="ramp"):
    """Uphill ramp, flat top, downhill ramp."""
    import math
    a = math.radians(deg); t = 0.2; h = L * math.sin(a); c = L * math.cos(a); o = ""
    for k, (cx, p) in enumerate(((x0 + c / 2, -a), (x0 + c + 1.0 + c / 2, a))):
        o += box(f"{pre}{k}", cx - math.sin(p) * t / 2, y, h / 2 - math.cos(a) * t / 2, L, w, t, p)
    return o + box(f"{pre}top", x0 + c + 0.5, y, h / 2, 1.0, w, h)


def blocks(hmax, seed=1, x0=0.6, y0=-1.05, ni=10, nj=8):
    r, o = random.Random(seed), ""
    for i in range(ni):
        for j in range(nj):
            h = r.uniform(0.002, hmax); g = 0.35 + 0.35 * h / hmax
            o += box(f"b{i}_{j}", x0 + 0.3 * i, y0 + 0.3 * j, h / 2, 0.3, 0.3, h, col=f"{g:.2f} {g:.2f} {g + .06:.2f}")
    return o



def loose(name, x, y, s, m, col="0.75 0.6 0.4"):
    """Light box that the robot may knock over."""
    return (f'Solid {{ translation {x:.3f} {y:.3f} {s / 2:.3f} name "{name}" children [ DEF S{name} Shape {{ appearance PBRAppearance {{ baseColor {col} roughness 1 metalness 0 }} '
            f'geometry Box {{ size {s} {s} {s} }} }} ] boundingObject USE S{name} physics Physics {{ density -1 mass {m} }} }}\n')


def obstacles():
    """Obstacle course: three lanes in front of the robot (start at 0,0 facing +x), then a slalom and boxes.
    Middle: 2/4/2 cm steps and 1 cm slats; left (+y): 10 deg ramp; right (-y): blocks up to 3 cm and a carpet."""
    o = ""
    # middle lane: steps and slats
    o += box("st2a", 1.1, 0, 0.01, 0.6, 0.6, 0.02, col="0.55 0.6 0.68")
    o += box("st4", 1.7, 0, 0.02, 0.6, 0.6, 0.04, col="0.5 0.55 0.63")
    o += box("st2b", 2.3, 0, 0.01, 0.6, 0.6, 0.02, col="0.55 0.6 0.68")
    for k, x in enumerate((3.0, 3.35, 3.7)):
        o += box(f"slat{k}", x, 0, 0.005, 0.03, 0.6, 0.01, col="0.4 0.3 0.2")
    # left lane: 10 deg ramp
    o += ramp(10, x0=0.8, L=0.9, w=0.6, y=0.9, pre="rampL")
    # right lane: blocks up to 3 cm, then a carpet
    o += blocks(0.03, seed=3, x0=0.95, y0=-1.2, ni=6, nj=3)
    o += box("carpet", 3.3, -0.9, 0.005, 1.2, 0.9, 0.01, col="0.5 0.2 0.2", mat="carpet")
    # slalom between posts
    for k, (x, y) in enumerate(((4.6, 0.25), (5.3, -0.25), (6.0, 0.25), (6.7, -0.25))):
        o += box(f"post{k}", x, y, 0.2, 0.15, 0.15, 0.4, col="0.85 0.45 0.1")
    # light boxes to knock over
    for k, (x, y) in enumerate(((7.4, 0.15), (7.4, -0.15), (7.7, 0.0))):
        o += loose(f"box{k}", x, y, 0.12, 0.15)
    return o


if __name__ == "__main__":
    (H / "protos").mkdir(exist_ok=True); (H / "worlds").mkdir(exist_ok=True); fetch(); hands()
    for x in ("full", "resonance", "shaky"): proto(x)
    course = "Obstacle course: middle 2/4 cm steps and slats, left 10 deg ramp, right 3 cm blocks and carpet, then slalom and boxes"
    W = [("flat", "Flat floor; every world but resonance uses the most realistic robot: drive_shaky, fitted to the real robot shaking while walking", "", "shaky"), ("resonance", "Flat floor, robot that rocks more (drive_resonance)", "", "resonance"),
         ("ramp15", "15 degree ramp: up, top, down", ramp(15), "shaky"), ("uneven5", "Blocks of random height up to 5 cm", blocks(0.05), "shaky"),
         ("carpet", "Carpet 1 cm", box("carpet", 2.5, 0, 0.005, 4, 3, 0.01, col="0.5 0.2 0.2", mat="carpet"), "shaky"), ("obstacles", course, obstacles(), "shaky"),
         ("shaky", "Robot that shakes like the real one while walking (drive_shaky: ~70 ms motor lag, weak damping, soft sole; fitted to rlwalk_log_real_robot_4)", "", "shaky"),
         ("slippery", "Very slippery floor: foot friction 0.25 (normal floor 0.75; at 0.2 the policy slides even standing)", box("ice", 0, 0, 0.001, 20, 20, 0.002, col="0.78 0.86 0.92", mat="slippery"), "shaky")]
    for n, info, o, drive in W:
        world(f"nao_{n}", info, o, "nao_rl", drive); world(f"nao_{n}_naoqi", info + " | NAOqi 2.1.4 + RLWalk; Choregraphe: 127.0.0.1:9559", o, "nao_naoqi", drive)
    for c in ("nao_rl", "nao_naoqi"): (H / f"controllers/{c}/runtime.ini").write_text(f"[python]\nCOMMAND = {(H.parent / '.venv/Scripts/python.exe').as_posix()}\n")
    print("done:", *sorted(p.name for p in (H / "worlds").glob("*.wbt")))
