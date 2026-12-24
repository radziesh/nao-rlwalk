"""Training terrain: rows = difficulty level, columns = type. Everything in one heightfield."""
import numpy as np

CELL, PATCH, MARGIN = 0.04, 4.0, 2.0
LEVELS = 8
# flat / waves / blocks / steps down and up / ramp down (start on top) / ramp up / ramp + unevenness
TYPES = ["flat", "wave", "blocks", "steps_dn", "steps_up", "ramp_dn", "ramp_up", "ramp_dn_rough", "ramp_up_rough", "blocks"]
MAX_STEP, MAX_DEG = 0.05, 16.0
BASE = 0.5   # zero level above the hfield bottom


def _smooth_noise(rng, n, wl):
    """Continuous noise 0..1 with a wavelength of ~wl [m]."""
    k = max(3, int(np.ceil(n * CELL / wl)) + 2)
    g = rng.random((k, k)); x = np.linspace(0, k - 1.001, n); i = x.astype(int); f = x - i
    f = f * f * (3 - 2 * f)
    a = g[i] * (1 - f[:, None]) + g[i + 1] * f[:, None]
    return a[:, i] * (1 - f) + a[:, i + 1] * f


def _blocks(rng, n, h):
    """Tiles with a 16-40 cm side and random height 0..h."""
    z = np.zeros((n, n)); s = int(rng.integers(4, 11))
    k = n // s + 1
    g = rng.random((k, k)) * h
    z[:] = np.kron(g, np.ones((s, s)))[:n, :n]
    return z


def patch(kind, level, rng, n=int(PATCH / CELL)):
    d = (level + 1) / LEVELS
    ax = (np.arange(n) + 0.5) * CELL - PATCH / 2
    X, Y = np.meshgrid(ax, ax)
    r = np.maximum(np.abs(X), np.abs(Y))
    z = np.zeros((n, n))
    if kind == "wave":
        z = MAX_STEP * d * _smooth_noise(rng, n, rng.uniform(0.15, 0.5))
    elif kind == "blocks":
        z = _blocks(rng, n, MAX_STEP * d)
    elif kind.startswith("steps"):
        w = rng.uniform(0.30, 0.45)                   # step depth
        k = np.clip(np.ceil((r - 0.35) / w), 0, 4)    # 4 steps up to 5 cm high
        z = (4 - k) * MAX_STEP * d * (-1 if "up" in kind else 1)
    elif kind.startswith("ramp"):
        slope = np.tan(np.radians(MAX_DEG * d))
        top = 0.4
        rim = PATCH / 2 - 0.2
        z = slope * (rim - np.clip(r, top, rim))      # pyramid
        if "up" in kind:
            z = -z
        if "rough" in kind:
            z = z + 0.02 * d * _smooth_noise(rng, n, 0.15)
    # the patch edge goes down to zero so that transitions are continuous
    if not kind.startswith(("ramp", "steps")):
        z = z * np.clip((PATCH / 2 - r) / 0.12, 0, 1)
    return z


def make(seed=0):
    rng = np.random.default_rng(seed)
    n, mg = int(PATCH / CELL), int(MARGIN / CELL)
    H = np.zeros((LEVELS * n + 2 * mg, len(TYPES) * n + 2 * mg), np.float32)
    org = np.zeros((LEVELS, len(TYPES), 2), np.float32)
    hy, hx = (H.shape[0] - 1) * CELL / 2, (H.shape[1] - 1) * CELL / 2
    for l in range(LEVELS):
        for t, k in enumerate(TYPES):
            a, b = mg + l * n, mg + t * n
            H[a:a + n, b:b + n] = patch(k, l, rng)
            org[l, t] = ((b + n / 2 - 0.5) * CELL - hx, (a + n / 2 - 0.5) * CELL - hy)
    return H, org, hx, hy
