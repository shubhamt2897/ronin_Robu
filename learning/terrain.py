"""Uneven ground for training and testing, as a height map of 5 cm squares."""
import numpy as np

SIZE, HALF, TOP = 129, 3.2, 0.06     # points per side, half width in m, highest possible point in m
KINDS = ("bumps", "steps", "hills", "cobbles", "road_bump", "platform")
# test course: metres walked where each part begins, kind, share of the chosen height
COURSE = ((0.0, None, 0), (0.40, "bumps", 0.5), (1.00, "steps", 0.5), (1.75, "hills", 1.0))
TEX = 1024


def cobbles(rows, cols, rng):
    """Heights from 0 to 1, one value every 5 cm. A stone is 3 x 3 values. The joints between real stones are at most 1 cm wide.
    The 15 cm long sole passes over them, so only the different heights of the stones matter."""
    top = rng.uniform(0, 1, (rows // 3 + 1, cols // 3 + 2))
    r = np.arange(rows)[:, None]
    return top[r // 3, (np.arange(cols) + r // 3 % 2) // 3]


def make(kind, mm, rng):
    """Heights in m. bumps: rough ground. steps: tiles of 25 cm at different heights. hills: smooth waves.
    cobbles: rows of 15 cm stones at different heights.
    road_bump: rounded bump across the way. platform: step up, walk on top, step down."""
    n, h = SIZE, mm / 1000
    if kind == "bumps":
        z = rng.uniform(0, h, (n, n))
    elif kind == "steps":
        c = 5
        small = rng.uniform(0, h, (n // c + 2, n // c + 2))
        z = np.kron(small, np.ones((c, c)))[:n, :n]
    elif kind == "cobbles":
        z = cobbles(n, n, rng) * h
    elif kind == "hills":
        x = np.linspace(-HALF, HALF, n)
        X, Y = np.meshgrid(x, x)
        z = np.zeros((n, n))
        for _ in range(3):
            a, w, p = rng.uniform(0, np.pi), rng.uniform(0.8, 1.6), rng.uniform(0, 2 * np.pi)
            z += np.sin(2 * np.pi * (np.cos(a) * X + np.sin(a) * Y) / w + p)
        z = (z - z.min()) / np.ptp(z) * h
    elif kind in ("road_bump", "platform"):      # across the way, in front of and behind the start
        far = np.abs(np.linspace(-HALF, HALF, n))[:, None] * np.ones((1, n))
        if kind == "road_bump":      # rounded, 30 cm long, one every metre
            u = ((far - 0.45) % 1.0) / 0.30
            z = np.where((far > 0.45) & (u < 1), np.sin(np.pi * np.clip(u, 0, 1)) ** 2, 0) * h
        else:                        # step up, 60 cm of flat top, step down
            z = np.where((far > 0.45) & ((far - 0.45) % 1.2 < 0.60), h, 0.0)
        return z
    elif kind == "course":           # everything in one walk, straight ahead (forward is -y)
        ahead = -np.linspace(-HALF, HALF, n)[:, None]
        z = np.zeros((n, n))
        for (a, k, share), b in zip(COURSE, [c[0] for c in COURSE[1:]] + [99]):
            if k:
                part = make(k, mm * share, rng)
                z += part * np.clip((ahead - a) / 0.05, 0, 1) * np.clip((b - ahead) / 0.05, 0, 1)
        return z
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


def picture(z, stones=False):
    """Colours for the ground: dark is low, yellow is high, with shaded slopes and a line every 25 cm. stones: 1 cm joints instead of the lines."""
    k = (np.arange(TEX) + 0.5) / TEX * (SIZE - 1)
    i = np.minimum(k.astype(int), SIZE - 2)
    f = k - i
    r = z[:, i] * (1 - f) + z[:, i + 1] * f
    h = r[i] * (1 - f)[:, None] + r[i + 1] * f[:, None]
    t = h / max(h.max(), 1e-6)
    ramp = np.array([[96, 108, 140], [70, 150, 165], [150, 190, 130], [250, 205, 95]], float)
    c = np.stack([np.interp(t, np.linspace(0, 1, 4), ramp[:, j]) for j in range(3)], -1)
    gy, gx = np.gradient(h, 2 * HALF / TEX)
    c *= np.clip(1 + 3.0 * (gx - gy), 0.55, 1.35)[..., None]
    if stones:
        row = np.floor((k + 0.5) / 3).astype(int)[:, None]
        joint = (np.abs((k[:, None] + 0.5) % 3 - 1.5) > 1.4) | (np.abs((k[None] + row % 2 + 0.5) % 3 - 1.5) > 1.4)
        c[joint] *= 0.45
        return np.clip(c, 0, 255).astype(np.uint8)[::-1]
    x = (np.arange(TEX) + 0.5) / TEX * 2 * HALF
    line = np.minimum(x % 0.25, 0.25 - x % 0.25) < 0.004
    c[line] *= 0.7
    c[:, line] *= 0.7
    return np.clip(c, 0, 255).astype(np.uint8)[::-1]


def add_to(spec, material=None):
    """Adds the height map to a robot spec. It lies on the normal floor and is flat until filled."""
    import mujoco
    h = spec.add_hfield()
    h.name, h.nrow, h.ncol, h.size, h.userdata = "ground", SIZE, SIZE, [HALF, HALF, TOP, 0.05], np.zeros(SIZE * SIZE)
    g = spec.worldbody.add_geom()
    g.name, g.type, g.hfieldname = "ground", mujoco.mjtGeom.mjGEOM_HFIELD, "ground"
    g.contype, g.conaffinity = 1, 1              # must be on when compiling, switched off later when not needed
    if material:                     # pictures only: a texture that is coloured by height
        t = spec.add_texture()
        t.name, t.type, t.nchannel = "ground", mujoco.mjtTexture.mjTEXTURE_2D, 3
        t.builtin, t.width, t.height = mujoco.mjtBuiltin.mjBUILTIN_FLAT, TEX, TEX
        a = spec.add_material()
        a.name, a.texuniform, a.specular = "ground", False, 0.1
        a.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "ground"
        g.material = "ground"
