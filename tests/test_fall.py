"""After a detected fall: all motors limp in the same DCM cycle, no more positions sent, policy stopped - in every phase.
  python tests/test_fall.py        (uses build/webots/core.dll from webots/deploy.py)"""
import ctypes as ct, math, pathlib, sys
R = pathlib.Path(__file__).resolve().parent.parent; sys.path.insert(0, str(R))
from nao.config import DEFAULT

STATE = "IDLE PREP CALIB TAKEOVER RUN FINISH DONE LIMP FAILED".split(); F = ct.c_float * 51
L = ct.CDLL(str(R / "build/webots/core.dll")); L.t_why.restype = ct.c_char_p


def sensors(pitch=0., rate=0., kg=3.4): return F(0, rate, 0, 0, 0, -9.81, 0, pitch, *map(float, DEFAULT), *[.2] * 11, *[kg / 8] * 8, *[0.] * 7)


class Run:
    def __init__(self): L.t_new(); L.t_prep(); self.t = 1000; self.q, self.ms, self.st = (ct.c_float * 17)(), ct.c_int(), ct.c_int()
    def tick(self, **k): self.t += 10; pos = L.t_tick(sensors(**k), self.t, self.q, ct.byref(self.ms), ct.byref(self.st)); return bool(pos), self.st.value, STATE[L.t_state()]
    def until(self, s, **k):
        for _ in range(3000):
            if self.tick(**k)[2] == s: return
        raise AssertionError(f"{s} not reached, state {STATE[L.t_state()]}: {L.t_why().decode()}")


def fall(r, name):
    out = None
    for i in range(40):                                                       # falls forward at 3 rad/s
        a = .03 * i; out = r.tick(pitch=min(a, 1.5), rate=3.)
        if out[2] == "LIMP": break
        assert out[1] != 0
    assert out == (False, 0, "LIMP") and L.t_why() == b"fall", (name, out, L.t_why())
    after = [r.tick(pitch=1.5) for _ in range(300)]                             # lies on the floor for 3 s
    assert not any(p for p, _, _ in after) and all(s <= 0 for _, s, _ in after) and after[0][1] == 0 and after[-1][2] == "LIMP", name
    L.t_begin(0); L.t_cmd((ct.c_float * 3)(.3, 0, 0)); assert r.tick()[2] == "LIMP", name      # neither the sequence nor the joystick revives it
    print(f"{name:12s} limp at {math.degrees(a):.0f} deg, policy stopped, stays limp")


r = Run(); [r.tick() for _ in range(150)]; fall(r, "standing up")
r = Run(); [r.tick(pitch=1.4, kg=0.) for _ in range(100)]; [r.tick(pitch=.9, kg=1.) for _ in range(100)]
assert STATE[L.t_state()] == "PREP"; print("getting up from the floor is not mistaken for a fall")
for s in ("CALIB", "TAKEOVER", "RUN"):
    r = Run(); r.tick(); L.t_begin(0); r.until(s); [r.tick() for _ in range(20)]; fall(r, s)
r = Run(); r.tick(); L.t_begin(0); r.until("RUN"); L.t_req(2); r.until("FINISH"); fall(r, "FINISH")
