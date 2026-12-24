# -*- coding: utf-8 -*-
"""Measurements for NAO V5 model identification (run ON THE ROBOT, Python 2.7).

  python measure.py MODE [--no-fall-manager] [--yes]

  steps    ~75 s  STANDING: ankle steps of 1 and 2 deg, then silence -> free rocking, stiffness, damping
  upright  ~75 s  STANDING: the same with knees at ~17 deg (the pose in which the rocking grew)
  ankles   ~85 s  STANDING: AnklePitch chirp 0.5-5 Hz, amplitudes 0.25 / 0.5 / 1 deg
  sides    ~85 s  STANDING: AnkleRoll + HipRoll chirp (shifting the weight sideways)
  knees    ~85 s  STANDING: knee chirp (hip and ankle compensate, torso vertical)
  air      ~4 min SUSPENDED: steps and chirp of every leg joint
  imu      ~40 s  IN HANDS, stiff: rock the torso front-back, then sideways, 1-3 Hz, about +-10 deg
  fsr      manual: successive weights / arrangements, 5 s of recording each
  slack    manual, robot LYING/IN HANDS, stiff: move every joint back and forth

Touching the head = all motors LIMP. Tilt > 17 deg in standing modes = LIMP. Ctrl+C = back to the pose and sit down.
The Fall Manager is disabled only by --no-fall-manager (needs consent on the robot's web page) and is always enabled again.
Result: meas_<mode>_<date>.csv. The trajectory goes to the DCM 0.4 s ahead with timestamps,
and act_ (what the DCM is sending now) and q_ (encoder) come from the same snapshot - the delay does not depend on Python's timing.
"""
import math
import sys
import threading
import time

ACT = ["HipYawPitch", "LHipRoll", "LHipPitch", "LKneePitch", "LAnklePitch", "LAnkleRoll",
       "RHipRoll", "RHipPitch", "RKneePitch", "RAnklePitch", "RAnkleRoll",
       "LShoulderPitch", "LShoulderRoll", "LElbowRoll", "RShoulderPitch", "RShoulderRoll", "RElbowRoll"]
HELD = [("HeadYaw", 0.0), ("HeadPitch", 0.0), ("LElbowYaw", -1.25), ("RElbowYaw", 1.25), ("LWristYaw", 0.0), ("RWristYaw", 0.0),
        ("LHand", 0.0), ("RHand", 0.0)]                      # hands always closed
LO = [-0.70, -0.35, -1.45, -0.05, -1.10, -0.36, -0.60, -1.45, -0.05, -1.10, -0.36, 0.2, 0.05, -1.4, 0.2, -1.2, 0.06]
HI = [0.60, 0.60, 0.45, 1.90, 0.85, 0.36, 0.35, 0.45, 1.90, 0.85, 0.36, 2.05, 1.2, -0.06, 2.05, -0.05, 1.4]
Q0 = [0.0, 0.0, -0.28, 0.54, -0.26, 0.0, 0.0, -0.28, 0.54, -0.26, 0.0, 1.5, 0.16, -0.45, 1.5, -0.16, 0.45]
QP = [0.0, 0.0, -0.155, 0.30, -0.145, 0.0, 0.0, -0.155, 0.30, -0.145, 0.0, 1.5, 0.16, -0.45, 1.5, -0.16, 0.45]
QJ = [0.0, 0.15, -0.28, 0.54, -0.26, 0.0, -0.15, -0.28, 0.54, -0.26, 0.0, 1.5, 0.45, -0.45, 1.5, -0.45, 0.45]
DEG = math.pi / 180
KNOT = 0.02            # spacing of trajectory knots [s]
AHEAD, BLOCK = 0.4, 10   # how far ahead in the DCM buffer [s], how many knots per send
TILT_MAX, TEMP_MAX, ERR_MAX = 0.30, 75.0, 0.30
P = "Device/SubDeviceList/"
STAND = ("steps", "upright", "ankles", "sides", "knees")
MANUAL = ("imu", "fsr", "slack")
# motion directions: joint -> coefficient
ANK = {4: 1.0, 9: 1.0}
KNE = {2: -0.5, 3: 1.0, 4: -0.5, 7: -0.5, 8: 1.0, 9: -0.5}
SIDE = {1: 1.0, 5: -1.0, 6: 1.0, 10: -1.0}


def clamp(q):
    q = [min(max(x, a), b) for x, a, b in zip(q, LO, HI)]
    if q[1] - q[6] < -0.04:                      # the legs do not cross
        q[1] = q[6] = 0.5 * (q[1] + q[6])
    return q


def chirp(t, T, f0=0.5, f1=5.0):
    """Sine with exponentially rising frequency f0->f1, faded at both ends."""
    k = math.log(f1 / f0) / T
    return min(1.0, t / 1.0, max(T - t, 0.0) / 0.5) * math.sin(2 * math.pi * f0 * (math.exp(k * t) - 1) / k)


def segments(mode):
    """[(time, function t -> u (rad), {joint: coef}, pose)]; trajectory q = pose + u*coef."""
    hold = lambda t: 0.0
    if mode in ("steps", "upright"):
        base, S = (Q0 if mode == "steps" else QP), [(3.0, hold, ANK)]
        for a in (1.0, -1.0, 2.0, -2.0):
            for rep in range(2):
                S.append((4.5, lambda t, a=a: a * DEG * min(t / 0.04, 1.0), ANK))        # step and 4.5 s of silence
                S.append((4.5, lambda t, a=a: a * DEG * max(1.0 - t / 0.04, 0.0), ANK))  # return and silence
    elif mode in ("ankles", "sides", "knees"):
        d = {"ankles": ANK, "sides": SIDE, "knees": KNE}[mode]
        base, S = Q0, [(2.0, hold, d)]
        for a in {"ankles": (0.25, 0.5, 1.0), "sides": (0.25, 0.5, 1.0), "knees": (0.5, 1.0, 2.0)}[mode]:
            S.append((25.0, lambda t, a=a: a * DEG * chirp(t, 25.0), d))
            S.append((2.0, hold, d))
    elif mode == "air":
        base, S = QJ, [(1.0, hold, ANK)]
        for j in range(11):
            for a in (1.0, -4.0):
                S.append((1.0, lambda t, a=a: a * DEG * min(t / 0.04, 1.0), {j: 1.0}))
                S.append((1.0, lambda t, a=a: a * DEG * max(1.0 - t / 0.04, 0.0), {j: 1.0}))
            for a in (0.5, 2.0):
                S.append((8.0, lambda t, a=a: a * DEG * chirp(t, 8.0, 0.7, 5.0), {j: 1.0}))
    else:
        raise ValueError(mode)
    return base, S


def traj(base, S, t):
    """(pose, segment no) at time t; after the end - base pose, no -1."""
    for i, (T, f, d) in enumerate(S):
        if t < T:
            q, u = list(base), f(t)
            for j, k in d.items():
                q[j] += k * u
            return clamp(q), i
        t -= T
    return list(base), -1


class Stop(Exception):
    pass


def hw(n):
    return "LHipYawPitch" if n == "HipYawPitch" else n


class Robot(object):
    LEG = ACT[:11]
    CMDJ = ["LHipYawPitch", "RHipYawPitch"] + ACT[1:] + [h[0] for h in HELD]

    def __init__(self, ip="127.0.0.1", port=9559):
        from naoqi import ALProxy
        self.px = lambda n: ALProxy(n, ip, port)
        self.mem, self.dcm, self.motion = [self.px(n) for n in ("ALMemory", "DCM", "ALMotion")]
        K = [("tdcm", "DCM/Time")]
        K += [("g" + a.lower(), P + "InertialSensor/Gyroscope%s/Sensor/Value" % a) for a in "XYZ"]
        K += [("a" + a.lower(), P + "InertialSensor/Accelerometer%s/Sensor/Value" % a) for a in "XYZ"]
        K += [("ang" + a.lower(), P + "InertialSensor/Angle%s/Sensor/Value" % a) for a in "XY"]
        K += [("q_" + n, P + hw(n) + "/Position/Sensor/Value") for n in ACT]
        K += [("act_" + n, P + hw(n) + "/Position/Actuator/Value") for n in ACT]
        K += [("i_" + n, P + hw(n) + "/ElectricCurrent/Sensor/Value") for n in self.LEG]
        K += [("fsr_%s%s%s" % (s, c[0], e[0]), P + "%sFoot/FSR/%s%s/Sensor/Value" % (s, c, e)) for s in "LR" for c in ("Front", "Rear") for e in ("Left", "Right")]
        K += [("head_" + c, P + "Head/Touch/%s/Sensor/Value" % c) for c in ("Front", "Middle", "Rear")]
        K += [("T_" + n, P + hw(n) + "/Temperature/Sensor/Value") for n in self.LEG] + [("bat", P + "Battery/Charge/Sensor/Value")]
        old = {"GyroscopeX": "GyrX", "GyroscopeY": "GyrY", "GyroscopeZ": "GyrZ", "AccelerometerX": "AccX", "AccelerometerY": "AccY", "AccelerometerZ": "AccZ", "DCM/Time": "DCM/time"}
        v = self.mem.getListData([k for _, k in K])
        for i, x in enumerate(v):
            if x is None:
                for a, b in old.items():
                    K[i] = (K[i][0], K[i][1].replace(a, b))
        self.names, self.keys = [n for n, _ in K], [k for _, k in K]
        v = self.mem.getListData(self.keys)
        miss = [n for n, x in zip(self.names, v) if x is None]
        self.has_time = "tdcm" not in miss
        if miss:
            print("WARNING, missing keys: %s" % miss)
        if any(n[:2] in ("q_", "an", "he") or n[:4] == "act_" for n in miss):
            raise RuntimeError("Essential sensors missing (positions, angles, head touch) - not starting")
        self.ix = dict((n, i) for i, n in enumerate(self.names))
        self.iq = [self.ix["q_" + n] for n in ACT]
        self.ia = [self.ix["act_" + n] for n in ACT]
        self.dcm.createAlias(["pomPos", [P + j + "/Position/Actuator/Value" for j in self.CMDJ]])
        self.dcm.createAlias(["pomStiff", [P + j + "/Hardness/Actuator/Value" for j in self.CMDJ]])
        self.fm_off, self.halt, self.done = False, False, False

    def watch(self, port=9559):
        """Separate thread: a head touch makes the motors limp also while standing up, sitting down and waiting for Enter.
        After the touch it keeps releasing them until the program ends, because a running ALMotion move could restore the stiffness."""
        from naoqi import ALProxy
        mem, keys = ALProxy("ALMemory", "127.0.0.1", port), [P + "Head/Touch/%s/Sensor/Value" % c for c in ("Front", "Middle", "Rear")]

        def loop():
            bad = 0
            while not self.done:
                try:
                    if max(x or 0.0 for x in mem.getListData(keys)) > 0.5:
                        self.halt = True
                    if self.halt:
                        self.limp()
                    bad = 0
                except RuntimeError:
                    bad += 1
                    if bad == 20:
                        print("WARNING: the head touch watchdog cannot read the sensors")
                time.sleep(0.03)
        th = threading.Thread(target=loop)
        th.daemon = True
        th.start()

    def check(self):
        if self.halt:
            raise Stop("head touch")

    def read(self):
        t = None if self.has_time else self.dcm.getTime(0)
        v = [0.0 if x is None else float(x) for x in self.mem.getListData(self.keys)]
        if t is not None:
            v[0] = t
        return v

    def touched(self, v):
        i = self.ix["head_Front"]
        return max(v[i:i + 3]) > 0.5

    def queue(self, times, qs, how="Merge"):
        """Trajectory knots (DCM time [ms], pose 17) into the DCM buffer."""
        full = [[q[0], q[0]] + list(q[1:]) + [h[1] for h in HELD] for q in qs]
        self.dcm.setAlias(["pomPos", how, "time-separate", 0, [int(t) for t in times], [[float(f[j]) for f in full] for j in range(len(self.CMDJ))]])

    def stiff(self, x, ms):
        s = [x] * 18 + [(0.3 if "Hand" in h[0] else 0.5) if x > 0 else 0.0 for h in HELD]
        self.dcm.setAlias(["pomStiff", "ClearAll", "time-separate", 0, [self.dcm.getTime(ms)], [[float(a)] for a in s]])

    def limp(self):
        try:
            self.stiff(0.0, 0)
        finally:
            self.motion.setStiffnesses("Body", 0.0)

    def fall_manager(self, on):
        try:
            self.motion.setFallManagerEnabled(bool(on))
            return bool(self.motion.getFallManagerEnabled()) == bool(on)
        except RuntimeError as e:
            print("Fall Manager: %s" % e)
            return False

    def prepare(self, q, stand):
        try:
            life = self.px("ALAutonomousLife")
            if life.getState() != "disabled":
                life.setState("disabled")
                time.sleep(2)
        except RuntimeError as e:
            print("ALAutonomousLife: %s" % e)
        self.motion.stiffnessInterpolation("Body", 1.0, 2.0)
        self.check()
        if stand and not self.px("ALRobotPosture").goToPosture("StandInit", 0.2):
            raise RuntimeError("Could not reach StandInit")
        self.check()
        self.motion.angleInterpolation(["LHipYawPitch"] + ACT[1:] + [h[0] for h in HELD], [float(x) for x in q] + [h[1] for h in HELD], 4.0, True)
        self.check()
        self.motion.setSmartStiffnessEnabled(False)
        self.stiff(1.0, 300)
        time.sleep(0.8)
        self.check()


class Log(object):
    def __init__(self, r, name):
        self.r, self.f, self.n, self.last = r, open(name, "w"), 0, None
        self.f.write(",".join(r.names + ["segment"]) + "\n")
        self.ang0, self.bad, self.hot = None, 0, 0

    def step(self, seg, stand, check=True):
        """Reading + safety + logging (new DCM cycles only)."""
        r, v = self.r, self.r.read()
        if r.halt or r.touched(v):
            raise Stop("head touch")
        i = r.ix["angx"]
        a = v[i:i + 2]
        if self.ang0 is None:
            self.ang0 = a
        if stand and max(abs(x - y) for x, y in zip(a, self.ang0)) > TILT_MAX:
            raise Stop("tilt %.0f deg" % (max(abs(x) for x in a) / DEG))
        if check:
            e = max(abs(v[p] - v[q]) for p, q in zip(r.iq[:11], r.ia[:11]))
            self.bad = self.bad + 1 if e > ERR_MAX else 0
            if self.bad > 20:
                raise Stop("a joint does not follow the command (something blocking it?)")
        t = r.ix["T_HipYawPitch"]
        self.hot = self.hot + 1 if max(v[t:t + 11]) > TEMP_MAX else 0
        if self.hot > 20:
            raise Stop("motor hotter than %.0f C" % TEMP_MAX)
        if v[0] != self.last:
            self.f.write("%d," % int(v[0]) + ",".join("%.5f" % x for x in v[1:]) + ",%d\n" % seg)
            self.last = v[0]
            self.n += 1
        return v


def play(r, log, base, S, stand):
    """Sends the trajectory ahead of time while logging the sensors."""
    total = sum(s[0] for s in S)
    t0 = r.dcm.getTime(0) + 300
    k, K = 0, int(total / KNOT) + 1
    now, shown = r.dcm.getTime(0), -10
    while now < t0 + 1000 * total + 300:
        if k < K and t0 + 1000 * KNOT * k < now + 1000 * AHEAD:
            n = min(BLOCK, K - k)
            if k and t0 + 1000 * KNOT * k < now + 20:            # stall: shift the rest instead of catching up with a jump
                t0 = now + 60 - 1000 * KNOT * k
            r.queue([t0 + 1000 * KNOT * (k + i) for i in range(n)], [traj(base, S, KNOT * (k + i))[0] for i in range(n)], "Merge" if k else "ClearAll")
            k += n
        t = (now - t0) / 1000.0
        log.step(traj(base, S, max(t, 0.0))[1], stand)
        if t - shown > 10:
            shown = t
            print("  %3d / %d s" % (max(t, 0), total))
        time.sleep(0.003)
        now = r.dcm.getTime(0)


def record(r, log, seconds, seg):
    t = time.time()
    while time.time() - t < seconds:
        log.step(seg, False, False)
        time.sleep(0.003)


def ask(s):
    try:
        return raw_input(s)
    except NameError:
        return input(s)


def manual(r, log, mode):
    if mode == "imu":
        for i, s in enumerate(("do not move it (5 s)", "rock FRONT-BACK (15 s)", "rock SIDEWAYS (15 s)")):
            print("%d: %s" % (i, s))
            record(r, log, (5, 15, 15)[i], i)
    elif mode == "slack":
        for i, n in enumerate(ACT[:11]):
            ask("%s: press Enter, then gently move this joint back and forth for 6 s " % n)
            record(r, log, 6, i)
    else:
        i, notes = 0, []
        while True:
            s = ask("Describe the arrangement (e.g. 'LFL 500g', 'stands on left'; empty = finish): ")
            if not s:
                break
            record(r, log, 5, i)
            notes.append("%d;%s" % (i, s))
            i += 1
        g = open(log.f.name.replace(".csv", "_notes.txt"), "w")
        g.write("\n".join(notes) + "\n")
        g.close()


def main(argv):
    a = [x for x in argv if not x.startswith("--")]
    mode = a[0] if a else ""
    if mode not in STAND + MANUAL + ("air",):
        print(__doc__)
        return 1
    stand = mode in STAND
    base, S = segments(mode) if mode not in MANUAL else (Q0, None)
    r = Robot()
    no_fm = "--no-fall-manager" in argv
    print({True: "The robot STANDS on a flat, hard floor. Stay close, hands near, but do not touch it.", False: "Mode %s: robot suspended / in hands / lying - feet NOT on the floor." % mode}[stand])
    if no_fm:
        print("The Fall Manager will be DISABLED - the robot will not protect itself in a fall.")
    if "--yes" not in argv:
        ask("Enter = start (Ctrl+C = cancel) ")
    log = None
    r.watch()
    try:
        if no_fm:
            r.fm_off = True
            if not r.fall_manager(False):
                print("Could not disable the Fall Manager (no consent on the robot's web page?). Exiting without motion.")
                return 1
        if mode != "fsr":                                       # fsr: the motors stay as they are
            r.prepare(base, stand)
        log = Log(r, "meas_%s_%s.csv" % (mode, time.strftime("%m%d_%H%M%S")))
        try:
            if S:
                play(r, log, base, S, stand)
            else:
                manual(r, log, mode)
        except KeyboardInterrupt:
            print("interrupted - returning to the pose")
        if mode != "fsr":
            q = r.read()
            q = [q[i] for i in r.ia]
            t = r.dcm.getTime(100)
            r.queue([t + 20 * i for i in range(76)], [clamp([x + (y - x) * i / 75.0 for x, y in zip(q, Q0)]) for i in range(76)], "ClearAll")
            te = time.time()
            while time.time() - te < 1.8:
                log.step(-1, stand)
                time.sleep(0.01)
            if stand:
                r.motion.setSmartStiffnessEnabled(True)
                r.motion.rest()
                r.check()
            else:
                ask("Support the robot and press Enter = motors limp ")
                r.limp()
        r.check()
        return 0
    except Stop as e:
        r.limp()
        print("STOP: %s - all motors limp" % e)
        return 2
    except BaseException:
        r.limp()                                                # any other error: safely limp
        print("ERROR - all motors limp")
        raise
    finally:
        r.done = True
        if log:
            log.f.close()
            print("saved %s (%d cycles)" % (log.f.name, log.n))
        if r.fm_off:
            print("Fall Manager: %s" % ("enabled again" if r.fall_manager(True) else "WARNING, IT DID NOT COME BACK ON - run 'nao restart'"))
        try:
            r.motion.setSmartStiffnessEnabled(True)
        except RuntimeError:
            pass


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
