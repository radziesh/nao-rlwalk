"""Shared test scenario (MuJoCo, Webots, Webots + NAOqi): sudden WSADQE keys and light pushes."""
import math, random

LO, HI = (-.12, -.07, -.6), (.30, .07, .6)
KEYMAP = {"W": (HI[0], 0, 0), "S": (LO[0], 0, 0), "A": (0, HI[1], 0), "D": (0, LO[1], 0), "Q": (0, 0, HI[2]), "E": (0, 0, LO[2])}
# (time [s], held keys)
KEYS = [(0, ""), (3, "W"), (7, ""), (9, "Q"), (12, "E"), (15, ""), (17, "WQ"), (20, "WE"), (23, ""), (25, "A"), (27.5, "D"), (30, "S"), (33, ""), (40, "")]
# steering through a maze: calm driving, every key combination is held for 1.5-4 s
MAZE = [(0, ""), (3, "W"), (7, "WQ"), (9.5, "W"), (12.5, "WE"), (16, "W"), (18, "E"), (20.5, "W"), (24, "WA"), (26, "W"), (28, "Q"), (31, "WQ"), (34, "W"), (37, "D"), (39, "W"),
        (41, "S"), (43, "SQ"), (45, "E"), (47, "WE"), (50, "W"), (53, ""), (60, "")]
PUSH = [(5., 1., 0.), (13.5, 1., math.pi / 2), (35., 1.5, math.pi)]          # (time, impulse [N s], direction relative to the robot); lasts 0.1 s



def drive(seed, T=90):
    """Random driving like a person at the keyboard: a few moves in a row, a stop of 0.5-5 s, then forward again."""
    r = random.Random(seed); t, o = 3., [(0, "")]
    while t < T:
        for _ in range(r.randint(1, 4)): o.append((round(t, 2), r.choice("W W W WQ WE WQ WE WQ WE Q E Q E A D S WA WD SQ SE".split()) + r.choice(["", "", "2", "3", "4"]))); t += r.uniform(1., 4.)
        o.append((round(t, 2), "")); t += r.uniform(.5, 5.); o.append((round(t, 2), "W")); t += r.uniform(2., 5.)
    return [k for k in o if k[0] < T] + [(T, "")]


STRAIGHT = [(0, ""), (3, "1W"), (10, ""), (12, "2W"), (19, ""), (21, "3W"), (28, ""), (30, "5W"), (37, ""), (39, "")]      # W at 20/40/60/100 %
SIDE = [(0, ""), (3, "D"), (6.5, ""), (9, "A"), (12.5, ""), (15, "D"), (18.5, ""), (21, "A"), (24.5, ""), (26, "")]      # side steps, each from standing (A/D symmetry)


def select(name):
    """Scenario by name: maze, side, push<Ns>[@deg] or drive<seed>; returns (keys, pushes)."""
    if name and name.startswith("push"): J, d = (name[4:].split("@") + ["0"])[:2]; return [(0, ""), (8, "")], [(3., float(J), math.radians(float(d)))]      # push<Ns>[@deg]: one push while standing, 0 = from behind
    return (MAZE, []) if name == "maze" else (SIDE, []) if name == "side" else (STRAIGHT, []) if name == "straight" else (drive(int(name[5:])), []) if name else (KEYS, PUSH)


def velocity(keys, speed=1.):
    """Sum of the held keys (W+E = curve to the right), clipped to the range; digits 1-5 in the keys or speed = 20-100 %."""
    for k in keys:
        if k in "12345": speed = int(k) / 5
    v = [speed * sum(KEYMAP[k][i] for k in keys if k in KEYMAP) for i in range(3)]
    return [round(min(HI[i], max(LO[i], key_floor(v[i], i))), 3) for i in range(3)]


# The policy walks only when |vx| + |vy| + 0.25 |wz| >= 0.03; at 20-40 % a held key alone would stay below that (A/D 0.014-0.028 m/s)
# and the robot would just stand. A held key therefore gives at least this much on its axis (keyboard only, not analog sticks).
KEY_MIN = (.04, .04, .16)


def key_floor(x, i): return 0. if x == 0 else (x if abs(x) >= KEY_MIN[i] else math.copysign(KEY_MIN[i], x))


def keys_at(t): return [k for tt, k in KEYS if tt <= t][-1] if t >= 0 else ""
