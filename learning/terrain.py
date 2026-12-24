"""Uneven ground for training and testing, as a height map of 5 cm squares."""
import numpy as np

SIZE, HALF, TOP = 129, 3.2, 0.06     # points per side, half width in m, highest possible point in m
KINDS = ("bumps", "steps", "hills")


def make(kind, mm, rng):
    """Heights in m. bumps: rough ground. steps: tiles of 25 cm at different heights. hills: smooth waves."""
    n, h = SIZE, mm / 1000
    if kind == "bumps":
        z = rng.uniform(0, h, (n, n))
    elif kind == "steps":
        c = 5
        small = rng.uniform(0, h, (n // c + 2, n // c + 2))
        z = np.kron(small, np.ones((c, c)))[:n, :n]
    elif kind == "hills":
        x = np.linspace(-HALF, HALF, n)
        X, Y = np.meshgrid(x, x)
        z = np.zeros((n, n))
        for _ in range(3):
            a, w, p = rng.uniform(0, np.pi), rng.uniform(0.8, 1.6), rng.uniform(0, 2 * np.pi)
            z += np.sin(2 * np.pi * (np.cos(a) * X + np.sin(a) * Y) / w + p)
        z = (z - z.min()) / np.ptp(z) * h
    else:
        return np.zeros((n, n))
    # level around the start, so that the robot can begin standing
    x = np.linspace(-HALF, HALF, n)
    r = np.hypot(*np.meshgrid(x, x))
    f = np.clip((r - 0.18) / 0.12, 0, 1)
    return z * f


def height(maps, xy):
    """Ground height under points xy (robots, points, 2). maps: (robots, SIZE, SIZE)."""
    g = np.clip((xy + HALF) / (2 * HALF) * (SIZE - 1), 0, SIZE - 1.001)
    i = g.astype(int)
    f = g - i
    e = np.arange(len(maps))[:, None]
    x, y, a, b = i[..., 0], i[..., 1], f[..., 0], f[..., 1]
    return ((1 - a) * (1 - b) * maps[e, y, x] + a * (1 - b) * maps[e, y, x + 1]
            + (1 - a) * b * maps[e, y + 1, x] + a * b * maps[e, y + 1, x + 1])


def add_to(spec, material=None):
    """Adds the height map to a robot spec. It lies on the normal floor and is flat until filled."""
    import mujoco
    h = spec.add_hfield()
    h.name, h.nrow, h.ncol, h.size, h.userdata = "ground", SIZE, SIZE, [HALF, HALF, TOP, 0.05], np.zeros(SIZE * SIZE)
    g = spec.worldbody.add_geom()
    g.name, g.type, g.hfieldname = "ground", mujoco.mjtGeom.mjGEOM_HFIELD, "ground"
    g.contype, g.conaffinity = 1, 1              # must be on when compiling, switched off later when not needed
    if material:
        g.material = material
