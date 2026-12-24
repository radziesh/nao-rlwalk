"""Robot in Webots driven by the real NAOqi 2.1.4 (simulator-sdk) with the RLWalk module, the same as on the robot.

The controller keeps real time (class Pace). After "NAOqi ready" you can connect Choregraphe to 127.0.0.1:9559.
Keys: T = RLWalk.start, X = RLWalk.stop, U = RLWalk.standUp (gets up through ALMotion, also from the floor, without the policy), hold W/S A/D Q/E = forward-back / sideways / turn, two keys at once = curve (W+E), 1-5 = speed 20-100%,
P / O = 1.5 / 3 Ns push from a random side, arrows = 3 Ns push from behind / front / side (Shift + arrow = 4.5 Ns, Ctrl + arrow = 1.5 Ns), L = 5 N hand pressure for 1 s, H = head touch.
Centre of mass shift: J / K = 0.5 cm to the left / right, I / M = 0.5 cm forward / back, C = back to the middle (argument --com dx,dy [m]).
Argument --delay MS: motor delay on top of what NAOqi adds. The default (15 ms) gives command -> ankle of about 60 ms, as on the robot (50-65 ms).
Argument --test result.json: the same scenario as in the nao_rl controller."""
import math, mmap, pathlib, socket, struct, subprocess, sys, threading, time

W = pathlib.Path(__file__).resolve().parents[2]
sys.path[:0] = [str(W / "naoqi"), str(W / "controllers/nao_rl")]
import naoqi as N
from nao_rl import Com, Film, HELD, Q0, Keyboard, Nao, Pushes, S, arg, clip, finish
from controller import Supervisor

DLL = (N.S / "lib/naoqi/rlwalk.dll").as_posix(); PORT = ("127.0.0.1", 17011)


def call(*a, t=40):
    try: r = N.qicli("call", *a, t=t).splitlines()[-1]
    except (subprocess.TimeoutExpired, IndexError): r = "no response"
    print(f"{' '.join(a)} -> {r}", flush=True); return r


background = lambda *a: threading.Thread(target=call, args=a, daemon=True).start()


class Velocity(threading.Thread):
    """Velocity over UDP 17005 (like the joystick): qicli takes about 0.3 s and would distort the key timing."""
    def __init__(self): super().__init__(daemon=True); self.v = [0., 0., 0.]; self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.on = False
    def run(self):
        k = int(time.time() * 1000)
        while True:
            if self.on: k += 1; self.s.sendto(("NRL1 %d %.3f %.3f %.3f 0" % (k, *self.v)).encode(), ("127.0.0.1", 17005))
            time.sleep(.02)


class Pace:
    """Real time accurate to < 1 ms. Webots' real-time mode with a 5 ms step reaches only about 0.8x on Windows, while NAOqi runs on the wall clock."""
    def __init__(self, rob, dt): self.r, self.h, self.nxt, self.paused = rob, dt / 1000, time.perf_counter(), rob.SIMULATION_MODE_PAUSE; rob.simulationSetMode(rob.SIMULATION_MODE_FAST)
    def wait(self):
        if self.r.simulationGetMode() == self.r.SIMULATION_MODE_REAL_TIME: self.r.simulationSetMode(self.r.SIMULATION_MODE_FAST)      # after resuming with the button
        self.nxt += self.h; d = self.nxt - time.perf_counter()
        if d < -.05: self.nxt = time.perf_counter()                            # pause or stall: do not catch up
        elif d > 0:
            if d > .002: time.sleep(d - .0015)
            while time.perf_counter() < self.nxt: pass


class Lockstep:
    """Physics waits while NAOqi stalls (Windows: 0.1-0.5 s now and then; the robot: never above 17 ms). The module counts its DCM cycles in shared memory.
    The same memory carries the yaw gyroscope and the motor currents, which the simulator SDK does not have (the robot does)."""
    def __init__(self): self.m = mmap.mmap(-1, 56, tagname="rlwalk_sim"); self.seen, self.t, self.n, self.longest, self.total = 0, 0., 0, 0., 0.; self.off = True
    def tick(self): return struct.unpack("i", self.m[:4])[0]
    def sensors(self, s): self.m[4:56] = struct.pack("12fi", s[2], *s[25:36], 1)
    def wait(self, on):
        """Called every 10 ms of simulation: allows 20 ms without a new DCM cycle, then holds the simulation (at most 2 s)."""
        k, now = self.tick(), time.perf_counter()
        if k != self.seen: self.seen, self.t, self.off = k, now, False; return
        if not on or self.off or now - self.t < .02: return
        while self.tick() == self.seen and now - self.t < 2.: time.sleep(.0005); now = time.perf_counter()
        d = now - self.t; self.n += d > .03; self.longest = max(self.longest, d); self.total += d; self.off = self.tick() == self.seen; self.seen, self.t = self.tick(), now      # off: the module has finished, do not wait until it runs again


class Bridge:
    """51 sensors and 6 encoders (head, elbow yaw, wrists) -> NAOqi bridge; returns 17 positions, the mean leg stiffness, the highest stiffness of all 23 joints and 6 positions."""
    def __init__(self): self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); self.s.settimeout(.05); self.t = []
    def __call__(self, x, held):
        p = [*x[8:25], *held, *x[:8], *x[36:51]]
        a = time.perf_counter()
        try: self.s.sendto(struct.pack("46f", *p), PORT); r = struct.unpack("46f", self.s.recv(400)); self.t.append(time.perf_counter() - a)
        except OSError: return None
        return (r[:17], sum(r[23:34]) / 11, max(r[23:46]), r[17:23], r[23:40]) if all(map(math.isfinite, r[:23])) else None


def main():
    S.KEYS, S.PUSH = S.select(arg("--scenario"))
    rob = Supervisor(); n = Nao(rob, d_ms=float(arg("--delay", 15))); dt = n.dt; com = Com(n, arg("--com")); kb, push, v, bridge, test = Keyboard(rob, dt), Pushes(n), Velocity(), Bridge(), arg("--test"); v.start()
    st = dict(ready=False, t0=None, end=None, t=0.); print("starting NAOqi 2.1.4 (about 20 s)...", flush=True); N.cleanup(); log = open(N.H / "home/naoqi.log", "w"); p = N.start(stdout=log, stderr=log)

    def getup():
        """Test: a fall, RLWalk.standUp, then the policy again."""
        state = lambda: N.qicli("call", "RLWalk.getState").splitlines()[-1]; look = lambda: dict(height=round(n.pos()[2], 3), tilt=round(math.degrees(max(map(abs, n.angles()))), 1), stiff=n.stiff)
        def until(words, s=60):
            e = time.time() + s; r = ""
            while time.time() < e and not any(w in r for w in words): time.sleep(.5); r = state()
            return r[:200]
        a = float(arg("--getup")); push.impulse(st["t"], 12., a); st["steps"] = [("fall", until(["LIMP"]))]; time.sleep(4); st["steps"].append(("on the floor", look()))
        st["G"] = []; st["g0"] = st["t"]; call("RLWalk.standUp"); st["steps"].append(("standUp", until(["finished", "LIMP", "ERROR"]))); time.sleep(2); st["steps"].append(("after standUp", look()))
        call("RLWalk.start"); st["steps"].append(("start", until(["running", "LIMP", "ERROR"]))); time.sleep(5); st["steps"].append(("policy 5 s", look())); st["end"] = state()

    def boot():
        for _ in range(40):
            time.sleep(1.5)
            try:
                if "ALBattery" in N.qicli("info", t=15): break
            except subprocess.TimeoutExpired: pass
        else: st["end"] = "NAOqi did not start (webots/naoqi/home/naoqi.log)"; print(st["end"], flush=True); return
        r = call("ALLauncher.launchLocal", DLL); st["ready"] = True; print("NAOqi ready. Choregraphe: 127.0.0.1:9559. U = only stand up (also after a fall), T = stand up and start the policy, then hold WSADQE = walk (W+E = curve), 1-5 = speed 20-100%, arrows = push from behind / front / side (Shift = stronger, Ctrl = weaker).", flush=True)
        if not test: return
        print("network time:", call("RLWalk.selftest"), flush=True); call("RLWalk.start")
        for _ in range(80):
            time.sleep(.5); r = N.qicli("call", "RLWalk.getState")
            if "running" in r: break
            if any(x in r for x in ("LIMP", "ERROR", "finished")): st["end"] = r.splitlines()[-1]; print(r, flush=True); return
        else: st["end"] = "did not start: " + r; return
        if arg("--getup"): return getup()
        time.sleep(.5); v.on = True; st["t0"] = st["t"]
        while st["t"] - st["t0"] < S.KEYS[-1][0]: time.sleep(.05)
        st["falling"] = [call("ALMemory.getData", k) for k in ("robotIsFalling", "robotHasFallen")]
        r = call("RLWalk.getState"); n.head = 1.; time.sleep(.3); print("after the head touch the motors are", "STIFF (error!)" if n.stiff else "limp", flush=True); st["head"] = not n.stiff; time.sleep(4); st["end"] = r       # the module writes its log after the motors go limp

    threading.Thread(target=boot, daemon=True).start(); every = max(1, round(10 / dt)); step = 0; live = False; goal = list(Q0); H = []; todo = list(S.PUSH); hold = None; speed = 1.; n.stiff = True; missed = 0
    yaws = [rob.getDevice(j + "S") for j in HELD]; [a.enable(dt) for a in yaws]; [m.setVelocity(5.) for m, _ in n.held[:6]]          # getting up needs the elbows, so NAOqi really moves these joints
    n.lo, n.hi = [m[0].getMinPosition() for m in n.mot], [m[0].getMaxPosition() for m in n.mot]                    # the full range: getting up goes beyond the range of the policy, which the module limits itself
    pace, lock, film = Pace(rob, dt), Lockstep(), Film(rob)
    while rob.step(dt) != -1:
        pace.wait(); step += 1; t = st["t"] = rob.getTime(); n.read(); now, new = kb.poll()
        if step == 2: n.target(Q0, 2000)                                      # until NAOqi turns the motors on, the robot stands in the start pose
        if step > 2 and step % every == 0:
            lock.wait(live and n.stiff)
            x = n.sensors(aged=False); lock.sensors(x); o = bridge(x, [a.getValue() for a in yaws])                                    # NAOqi already adds the measurement age
            if o:
                live |= st["ready"] and o[1] > .15
                if live: n.stiff = o[1] > .15; goal = o[0]; n.target(goal, 10); n.hold(o[3]); n.soft = [clip(k, 0., 1.) for k in o[4]]
                st["hard"] = o[2]
                if st["t0"] is not None and o[1] < .9 and "drop" not in st: st["drop"] = [round(t - st["t0"], 2), round(o[1], 2)]; st["log"] = (N.H / "home/naoqi.log").read_text(errors="replace").splitlines()[-4:]      # who released the motors: the log shows NAOqi's own safety reactions
            else: missed += 1
            if "g0" in st:
                T = t - st["g0"]
                if not st["G"] and film.dir:                                  # camera beside the robot
                    ch = rob.getRoot().getField("children"); vp = next(c for c in map(ch.getMFNode, range(ch.getCount())) if c.getTypeName() == "Viewpoint"); x, y, _ = n.pos()
                    vp.getField("follow").setSFString(""); vp.getField("orientation").setSFRotation([0, 1, 0, .45]); vp.getField("position").setSFVec3f([x - 1.3, y, .75])
                film(T); st["G"].append([T, time.perf_counter(), n.pos()[2], *map(math.degrees, n.angles()), o[1] if o else -1., lock.total, *n.qm, *goal, *[a.getValue() for a in yaws], *[x for _, x in n.held[:6]], *n.soft])
            c = S.velocity(now, speed)
            if st["t0"] is not None and t - st["t0"] <= S.KEYS[-1][0]:
                if not H: w0, tw = time.perf_counter(), t
                st["rt"] = (t - tw) / max(1e-3, time.perf_counter() - w0); T = t - st["t0"]; c = S.velocity(S.keys_at(T)); H.append(n.row(T, goal, "RUN" if n.stiff else "LIMP")); film(T)
                while todo and T >= todo[0][0]: _, J, a = todo.pop(0); push.impulse(t, J, a)
            elif any(c): v.on = True
            if c != hold: hold = c; v.v = c
        for k in new & set("12345"): speed = int(k) / 5; print(f"speed {20 * int(k)}%", flush=True)
        if "T" in new: background("RLWalk.start")
        if "U" in new: background("RLWalk.standUp")
        if "X" in new: background("RLWalk.stop")
        push.keys(t, new)
        if "L" in new: push.hand(t)
        n.head = 1. if "H" in now or n.head and test else 0.
        com.keys(new); push.drive(t); com.drive(); n.drive()
        if test and st["end"]: break
    N.stop(p)
    if test: finish(rob, test, dict(H=H, state="RUN" if H and H[-1][-1] == "RUN" else "?", why=st["end"], head=st.get("head"), max_stiffness=st.get("hard"), drop=st.get("drop"), stalls=[lock.n, round(lock.longest, 3), round(lock.total, 2)], log=st.get("log"), steps=st.get("steps"), getup=st.get("G"), falling=st.get("falling"), no_response=missed, bridge_ms=[round(1e3 * x, 2) for x in (sorted(bridge.t)[len(bridge.t) // 2], sorted(bridge.t)[int(len(bridge.t) * .99)])] if bridge.t else None, real_time=round(st.get("rt", 0), 2)))


if __name__ == "__main__": main()
