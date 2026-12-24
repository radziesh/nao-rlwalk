"""Webots controller without NAOqi: the same C/C++ code and the same network as in the robot module (build/webots/core.dll).

Keys (after clicking the 3D view): hold W/S = forward/back, A/D = sideways, Q/E = turn (release = stand), two keys at once = curve (W+E), 1-5 = speed 20-100%,
P / O = 1.5 / 3 Ns push from a random side, arrows = 3 Ns push from a chosen side (up = from behind, down = from the front, left / right = from that side),
Shift + arrow = 4.5 Ns, Ctrl + arrow = 1.5 Ns, L = 5 N hand pressure for 1 s, H = head touch (motors limp), R = restart.
Centre of mass shift (a robot heavier on one side): J / K = 0.5 cm to the left / right, I / M = 0.5 cm forward / back, C = back to the middle.
Joystick: python client/joystick.py 127.0.0.1
Arguments (controllerArgs): --drive full|resonance|shaky, --com dx,dy [m] (centre of mass shift), --test result.json (WSADQE scenario), --step result.json (ankle step)."""
import ctypes as ct, json, math, pathlib, random, shutil, sys, tempfile

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT), str(pathlib.Path(__file__).resolve().parent)]
from controller import Supervisor
from nao import config as C, scenario as S

STATE = ["IDLE", "PREP", "CALIB", "TAKEOVER", "RUN", "FINISH", "DONE", "LIMP", "FAILED"]
F3, F17, F51 = ct.c_float * 3, ct.c_float * 17, ct.c_float * 51
HYP_K, HELD = 60.0, {"HeadYaw": 0., "HeadPitch": 0., "LElbowYaw": -1.25, "RElbowYaw": 1.25, "LWristYaw": 0., "RWristYaw": 0.}
Q0 = [float(x) for x in C.DEFAULT]
clip = lambda x, a, b: min(b, max(a, x))
arg = lambda n, d=None: sys.argv[sys.argv.index(n) + 1] if n in sys.argv else d


class Nao:
    """Robot in Webots seen as through the DCM: 51 sensors, timed targets, stiffness. Motor as in nao/robot_sim.py
    (delay, PI with tanh saturation, torque lag); damping and constant friction are computed by Webots (protos/NaoRL_*.proto)."""

    def __init__(self, rob, d_ms=None):
        self.r, self.dt = rob, int(rob.getBasicTimeStep()); self.h = self.dt / 1000; self.me = rob.getSelf(); self.me.enablePoseTracking(self.dt); self.P = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.]; dev = rob.getDevice
        on = lambda n: (dev(n), dev(n).enable(self.dt))[0]
        self.gyro, self.acc = on("gyro"), on("accelerometer")
        self.fsr = [on(f"{s}Fsr{p}") for s in "LR" for p in ("FL", "FR", "RL", "RR")]; self.bump = [on(f"{s}Foot/Bumper/{p}") for s in "LR" for p in ("Left", "Right")]
        J = [("LHipYawPitch", "RHipYawPitch") if a == "HipYawPitch" else (a,) for a in C.ACT]
        self.mot = [[dev(j) for j in js] for js in J]; self.sen = [[on(j + "S") for j in js] for js in J]
        self.held = [(dev(n), x) for n, x in HELD.items()]
        for m, x in self.held: m.setVelocity(1.0)
        for s in "LR":                                                        # hands always closed
            self.held += [(dev(f"{s}Phalanx{k}"), 0.) for k in range(1, 9)]
        self.held_on = None
        self.variant = arg("--drive", "full"); p = json.loads((ROOT / "nao" / {"full": "drive.json", "shaky": "drive_shaky_v1.json"}.get(self.variant, f"drive_{self.variant}.json")).read_text())   # see WEBOTS_FILE in webots/make.py
        rl = ["Roll" in a or "Yaw" in a for a in C.ACT]; cap = [C.motor(a)[0] for a in C.ACT]
        self.kp = [p["kp"] * (p["kp_r"] if r else 1) * (p["kp_h"] if i in (2, 7) else 1) if i < 11 else 20. for i, r in enumerate(rl)]
        self.ts = [min(p["tsat"] * (1.54 if r else 1), c) if i < 11 else c for i, (r, c) in enumerate(zip(rl, cap))]
        self.ki, self.al = p["ki"], min(1., self.h / p["tf"]); self.buf = [None] * (round((p["d"] if d_ms is None else d_ms / 1000) / self.h) + 1)
        self.a = self.b = None; self.k = self.T = 1; self.stiff = False; self.soft = [1.] * 17; self.lo, self.hi = list(C.LO), list(C.HI); self.q = None; self.tau = [0.] * 17; self.I = [0.] * 11; self.head = 0.; self.rng = random.Random(int(arg("--seed", "1"))); self.old = None

    def rot(self): P = self.P; return [P[0], P[1], P[2], P[4], P[5], P[6], P[8], P[9], P[10]]
    def pos(self): return [self.P[3], self.P[7], self.P[11]]

    def read(self):
        P = self.me.getPose()                                                 # pose tracking: no waiting for Webots
        if len(P) == 16 and P[0] == P[0]: self.P = P
        self.q = [[s.getValue() for s in ss] for ss in self.sen]; self.qm = [sum(a) / len(a) for a in self.q]

    def angles(self):
        R = self.rot(); return [math.atan2(R[7], R[8]), math.asin(clip(-R[6], -1, 1))]

    def sensors(self, aged=True):
        """51 values as from ALMemory; aged: measurement from the previous DCM cycle (10 ms). The board angle mixes in acceleration (measured 1.4x)."""
        n = self.rng.gauss; R = self.rot(); ac = list(self.acc.getValues()); an = self.angles()
        lin = (clip(ac[1] / 9.81 - R[7], -1, 1), clip(-(ac[0] / 9.81 - R[6]), -1, 1))
        s = [x + n(0, .004) for x in self.gyro.getValues()] + [x + n(0, .05) for x in ac] + [a + .12 * l for a, l in zip(an, lin)] + [round(x / .00153) * .00153 for x in self.qm] + \
            [abs(t) / 2.2 + .15 for t in self.tau[:11]] + [.65 * abs(f.getValues()[2]) / 9.81 for f in self.fsr] + [float(b.getValue() > 0) for b in self.bump] + [self.head, 0., 0.]
        s = [x if x == x else 0. for x in s]; o, self.old = self.old or s, s; return o if aged else s

    def cmd(self):
        u = min(1., self.k / self.T); return [x + (y - x) * u for x, y in zip(self.a, self.b)]

    def target(self, q, ms):
        self.a = self.cmd() if self.b else list(self.qm); self.b, self.k, self.T = list(q), 0, max(1, round(ms / self.dt))

    def hold(self, q):
        """New targets of the joints the policy does not use, in the order of HELD (only NAOqi moves them)."""
        q = [clip(x, m.getMinPosition(), m.getMaxPosition()) if m.getMinPosition() < m.getMaxPosition() else x for (m, _), x in zip(self.held, q)]
        for i, x in enumerate(q):
            if abs(x - self.held[i][1]) > 1e-4:
                self.held[i] = (self.held[i][0], x)
                if self.held_on: self.held[i][0].setPosition(x)

    def drive(self):
        if self.held_on != self.stiff:                                        # head, elbow yaw, wrists and hands go limp together with the rest
            self.held_on = self.stiff
            for m, x in self.held: m.setPosition(x) if self.stiff else m.setTorque(0.)
        self.k += 1; self.buf.append(self.cmd() if self.b else list(self.qm)); u = self.buf.pop(0) or self.qm
        for i, ms in enumerate(self.mot):
            e = clip(u[i], self.lo[i], self.hi[i]) - self.qm[i]; ts = self.ts[i]
            if self.stiff and self.soft[i] > .02:
                ts *= self.soft[i]                                            # stiffness of one joint limits its current (NAOqi loosens some joints while getting up)
                if i < 11: self.I[i] = clip(self.I[i] + self.ki * self.h * e, -.5 * ts, .5 * ts)
                self.tau[i] += self.al * (ts * math.tanh((self.kp[i] * e + (self.I[i] if i < 11 else 0.)) / ts) - self.tau[i])
            else:
                self.tau[i] = 0.
                if i < 11: self.I[i] = 0.
            c = HYP_K * (self.q[i][0] - self.q[i][1]) / 2 if len(ms) == 2 else 0.       # HipYawPitch: one motor, two joints
            for mot, x in zip(ms, (self.tau[i] / len(ms) - c, self.tau[i] / len(ms) + c)): mot.setTorque(x)

    def row(self, t, cmd, state):
        """Test record row: t, roll, pitch, gyro XY [deg], ankle command and encoder L/R [deg], x, y, heading, load L/R [kg], state."""
        R = self.rot(); p = self.pos(); g = self.gyro.getValues(); f = [abs(x.getValues()[2]) / 9.81 for x in self.fsr]; d = math.degrees
        return [t, *map(d, self.angles()), d(g[0]), d(g[1]), d(cmd[4]), d(cmd[9]), d(self.qm[4]), d(self.qm[9]), p[0], p[1], math.atan2(R[3], R[0]), sum(f[:4]), sum(f[4:]), state]


ARROWS = {315: "UP", 317: "DOWN", 314: "LEFT", 316: "RIGHT"}         # Webots key codes of the arrows
# arrow -> push direction relative to the robot heading: up = the force points forward, i.e. a push from behind
AIM = {"UP": 0., "DOWN": math.pi, "LEFT": -math.pi / 2, "RIGHT": math.pi / 2}


class Keyboard:
    def __init__(self, rob, dt): self.kb = rob.getKeyboard(); self.kb.enable(dt); self.down = set()
    def poll(self):
        """(held letters, letters just pressed)"""
        now, k = set(), self.kb.getKey()
        while k != -1:
            if (k & 0xFFFF) < 256: now.add(chr(k & 0xFFFF).upper())
            elif (k & 0xFFFF) in ARROWS: now.add(("+" if k & self.kb.SHIFT else "-" if k & self.kb.CONTROL else "") + ARROWS[k & 0xFFFF])
            k = self.kb.getKey()
        new, self.old = now - self.down, self.down; self.down = now; return now, new


class Com:
    """Shifted centre of mass, as a torque on the torso: the moment the robot's weight has about a point dx, dy [m] off (torso frame)."""
    MG, STEP, MAX = 5.3 * 9.81, .005, .03
    def __init__(self, n, arg): self.n = n; self.d = [float(x) for x in arg.split(",")] if arg else [0., 0.]
    def keys(self, new):
        for k, i, s in (("J", 1, 1), ("K", 1, -1), ("I", 0, 1), ("M", 0, -1)):
            if k in new: self.d[i] = max(-self.MAX, min(self.MAX, round(self.d[i] + s * self.STEP, 3)))
        if "C" in new: self.d = [0., 0.]
        if new & set("JKIMC"): print("centre of mass shift: %+.1f cm forward, %+.1f cm left" % (100 * self.d[0], 100 * self.d[1]), flush=True)
    def drive(self):
        if self.d == [0., 0.]: return
        R = self.n.rot(); rx = R[0] * self.d[0] + R[1] * self.d[1]; ry = R[3] * self.d[0] + R[4] * self.d[1]
        self.n.me.addTorque([-self.MG * ry, self.MG * rx, 0.], False)


class Pushes:
    """Force at the torso centre of mass: 0.1 s (impulse) or steady pressure."""
    def __init__(self, n): self.n, self.F, self.end = n, None, 0.
    def impulse(self, t, J, direction=None): self._set(t, J / .1, .1, direction)
    def hand(self, t): self._set(t, 5., 1., None)
    def _set(self, t, F, T, direction):
        R = self.n.rot(); a = random.uniform(-math.pi, math.pi) if direction is None else math.atan2(R[3], R[0]) + direction; self.F, self.end = [F * math.cos(a), F * math.sin(a), 0.], t + T
    def keys(self, t, new):
        """P / O random side; arrows 3 Ns, Shift + arrow 4.5 Ns, Ctrl + arrow 1.5 Ns from the chosen side."""
        if "P" in new: self.impulse(t, 1.5)
        if "O" in new: self.impulse(t, 3.)
        for k in new:
            a = k.lstrip("+-")
            if a in AIM:
                J = {"+": 4.5, "-": 1.5}.get(k[0], 3.); self.impulse(t, J, AIM[a]); print("push %.1f Ns from %s" % (J, {"UP": "behind", "DOWN": "the front", "LEFT": "the left", "RIGHT": "the right"}[a]), flush=True)

    def drive(self, t):
        if self.F and t < self.end: self.n.me.addForce(self.F, False)


class Film:
    """--film DIR: pictures of the 3D view every 40 ms between --from and --to seconds of the scenario."""
    def __init__(self, rob): self.r, self.dir, self.a, self.b, self.nxt = rob, arg("--film"), float(arg("--from", "5")), float(arg("--to", "8")), 0.
    def __call__(self, T):
        if self.dir and self.a <= T <= self.b and T >= self.nxt: self.nxt = max(self.nxt, self.a) + .04; self.r.exportImage(f"{self.dir}/{T:07.3f}.jpg", 85)


def finish(rob, path, data):
    pathlib.Path(path).write_text(json.dumps(data)); print("TEST DONE", flush=True); rob.simulationQuit(0); rob.step(int(rob.getBasicTimeStep()))


def step_test(rob, n, path):
    """2 deg ankle step after 4 s: comparison with nao/robot_sim.py (tests/test_webots.py step)."""
    n.stiff = True; H = []; i = 0; q = list(Q0)
    while rob.step(n.dt) != -1:
        n.read(); t = i * n.h
        if i == 1: n.target(Q0, 2000)
        if t > 2.2 and i % round(.02 / n.h) == 0:
            q = list(Q0); d = math.radians(2) if t >= 4 else 0.; q[4] += d; q[9] += d; n.target(q, 20)
        n.drive(); H.append([t, math.degrees(n.gyro.getValues()[1]), math.degrees(n.angles()[1]), math.degrees(n.qm[4])]); i += 1
        if t > 7: return finish(rob, path, H)


def main():
    S.KEYS, S.PUSH = S.select(arg("--scenario"))
    rob = Supervisor(); n = Nao(rob); dt = n.dt
    if arg("--step"): return step_test(rob, n, arg("--step"))
    dll = pathlib.Path(tempfile.mkdtemp(prefix="nao_rlwalk_")) / "core.dll"; shutil.copy(ROOT / arg("--core", "build/webots/core.dll"), dll)      # copy: the original can be rebuilt while Webots is open
    L = ct.CDLL(str(dll)); L.t_why.restype = ct.c_char_p; L.t_trimv.restype = ct.c_float; L.t_trimw.restype = ct.c_float; L.t_new(); L.t_prep()
    if arg("--trim") is not None: L.t_trim(ct.c_float(float(arg("--trim"))), 0)      # fixed roll trim [deg] instead of the automatic one (tests)
    kb, push, test = Keyboard(rob, dt), Pushes(n), arg("--test"); com = Com(n, arg("--com")); rem = None
    if not test:
        try: from remote import Remote; rem = Remote(host="127.0.0.1")
        except OSError: print("joystick port busy - keyboard only", flush=True)
    q, ms, st = F17(*Q0), ct.c_int(), ct.c_int(); every = max(1, round(10 / dt)); step = 0; begun = False; last = None; t0 = None; H = []; FEET, FT = [], []; todo = list(S.PUSH); hold = [0., 0., 0.]; speed = 1.; n.stiff = True
    film = Film(rob); print(f"drive: {n.variant}. Hold WSADQE = walk (W+E = curve), 1-5 = speed 20-100%, P/O = push from a random side, arrows = push from behind / front / side (Shift = stronger, Ctrl = weaker), H = head touch, R = restart", flush=True)
    while rob.step(dt) != -1:
        step += 1; t = step * dt / 1000; n.read(); now, new = kb.poll()
        if step == 2: n.target(Q0, 2000)
        if step > 2 and step % every == 0:
            if not begun and t > 2.5: L.t_begin(0); begun = True
            name = STATE[L.t_state()]
            if t0 is None and name == "RUN": t0 = t + .5                                  # 1.5 s HOLD in the core, then 3 s of silence in the scenario
            c = S.velocity(now, speed)
            if rem:
                j = rem.poll()
                if rem.last is not None and not any(c): c = j
                if rem.stop: L.t_req(2); rem.stop = False
            if test: c = S.velocity(S.keys_at(t - t0)) if t0 else [0., 0., 0.]
            if c != hold: hold = c; print("velocity %.2f %.2f m/s, %.1f rad/s" % tuple(c), flush=True)
            L.t_cmd(F3(*c))
            if L.t_tick(F51(*n.sensors()), int(t * 1000), q, ct.byref(ms), ct.byref(st)): n.target(q, ms.value)
            if st.value >= 0: n.stiff = st.value == 1
            name = STATE[L.t_state()]
            if name != last: print(f"{t:6.2f} s  {name}: {L.t_why().decode()}", flush=True); last = name
            if rem and step % (20 * every) == 0: rem.reply({"RUN": "walking" if any(c) else "standing", "LIMP": "fallen", "FAILED": "fallen", "DONE": "finished"}.get(name, "standing"), c, math.degrees(max(map(abs, n.angles()))), 1.0, 40, 0)
            if test and t0 is not None:
                H.append(n.row(t - t0, q, name)); film(t - t0)
                if arg("--feet"):                                              # test: foot positions (are the feet sliding?)
                    if not FEET: FEET.extend(n.me.getFromProtoDef(j).getField("endPoint").getSFNode() for j in ("LAnklePitch", "RAnklePitch"))
                    FT.append([t - t0] + [c for f in FEET for c in f.getPosition()])
                while todo and t - t0 >= todo[0][0]: _, J, a = todo.pop(0); push.impulse(t, J, a)
            if test and (t0 is not None and t - t0 > S.KEYS[-1][0] or last in ("LIMP", "FAILED") or t > 110): return finish(rob, test, dict(H=H, FT=FT, state=last, why=L.t_why().decode(), trim=float(L.t_trimv()) * 57.29578, trimw=float(L.t_trimw()) * 57.29578))
        for k in new & set("12345"): speed = int(k) / 5; print(f"speed {20 * int(k)}%", flush=True)
        push.keys(t, new)
        if "L" in new: push.hand(t)
        if "H" in new: n.head = 1.
        if "R" in new: rob.worldReload()
        com.keys(new); push.drive(t); com.drive(); n.drive()


if __name__ == "__main__": main()
