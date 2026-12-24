"""Slideshow of all design versions, rendered with the same camera (docs/images/design_journey.gif and .mp4).

    MUJOCO_GL=egl python tools/journey.py      # needs mujoco, pillow, numpy, ffmpeg. On Windows leave out MUJOCO_GL
"""
import subprocess
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "images"
W, H = 1200, 640
NAVY, GOLD, CREAM, GREY, CARD = (22, 31, 70), (224, 165, 38), (243, 238, 227), (150, 160, 195), (222, 226, 238)
V = [
    ("v0.7.3r", "", "The original", ["Four SO-101 arms as arms and legs", "Robu desk robot as the head", "Twist-locks between the modules"]),
    ("v0.8", "_v0.8", "Legs that can balance", ["New hip yaw joint, hips closer together", "Two servos share each ankle", "New feet and quick-change hands"]),
    ("v0.9", "_v0.9", "Stronger and wired", ["Hip crank and stronger knee servos", "New chest, shoulders on bearings", "Adaptive three-finger hand, cable routes"]),
    ("v0.9.1", "_v0.9.1", "Ready to assemble", ["Locking screws can now be reached", "End stops in the twist-locks", "Three versions instead of four"]),
    ("v0.10", "_v0.10", "A head that nods", ["Head sits 25 mm lower", "Turns and nods with two servos", "Position feedback in the neck"]),
    ("v0.11", "_v0.11", "One lock everywhere", ["Same locking pin at waist, neck and dock", "Same hand on both arms", "Learns to walk in simulation"]),
]


def font(size, bold=True):
    for f in ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", "arialbd.ttf" if bold else "arial.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


def cutout(folder, stack, suffix, size, dist, look):
    """The robot in its start pose on a transparent background."""
    s = mujoco.MjSpec.from_file(str(ROOT / "ronin_stacks" / folder / f"ronin_{stack}{suffix}_scene.xml"))
    s.visual.global_.offwidth, s.visual.global_.offheight = max(size[0] * 2, 640), max(size[1] * 2, 480)
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    c, o = mujoco.MjvCamera(), mujoco.MjvOption()
    o.geomgroup[3] = 0
    o.sitegroup[:] = 0
    c.azimuth, c.elevation, c.distance, c.lookat[:] = 125, -10, dist, look
    with mujoco.Renderer(m, size[1] * 2, size[0] * 2) as r:
        r.update_scene(d, c, o)
        rgb = r.render()
        r.enable_segmentation_rendering()
        r.update_scene(d, c, o)
        g = r.render()[..., 0]
    a = np.zeros(g.shape, np.uint8)
    ok = g >= 0
    a[ok] = np.where(m.geom_type[np.clip(g[ok], 0, m.ngeom - 1)] == mujoco.mjtGeom.mjGEOM_MESH, 255, 0)
    im = Image.fromarray(np.dstack([rgb, a]))
    p = np.asarray(im.convert("RGBa").resize(size, Image.LANCZOS))
    return Image.fromarray(p, "RGBa").convert("RGBA")


def slide(i):
    folder, suffix, title, lines = V[i]
    im = Image.new("RGB", (W, H), NAVY)
    d = ImageDraw.Draw(im)
    d.rounded_rectangle([30, 30, 560, 530], 26, fill=CARD)
    d.rounded_rectangle([580, 292, 865, 530], 22, fill=CARD), d.rounded_rectangle([885, 292, 1170, 530], 22, fill=CARD)
    for stack, box, dist, look in (("humanoid", (50, 40, 540, 520), 1.2, (0, -0.05, .41)), ("desk_bimanual", (585, 297, 860, 525), .85, (0, -0.08, .22)),
                                   ("desk_companion", (890, 297, 1165, 525), .5, (0, 0, .13))):
        sfx = suffix + "_jaw" if folder == "v0.11" and stack != "desk_companion" else suffix      # same hand on both arms
        c = cutout(folder, stack, sfx, (box[2] - box[0], box[3] - box[1]), dist, look)
        im.paste(c, box[:2], c)
    d.text((590, 34), folder, font=font(54), fill=GOLD)
    d.text((590, 104), title, font=font(30), fill=CREAM)
    for k, t in enumerate(lines):
        d.ellipse([592, 164 + 38 * k, 602, 174 + 38 * k], fill=GOLD)
        d.text((616, 154 + 38 * k), t, font=font(23, False), fill=CREAM)
    # time line
    x = np.linspace(110, W - 110, len(V))
    d.line([x[0], 566, x[-1], 566], fill=GREY, width=3), d.line([x[0], 566, x[i], 566], fill=GOLD, width=5)
    for k, q in enumerate(x):
        r = 13 if k == i else 8
        d.ellipse([q - r, 566 - r, q + r, 566 + r], fill=GOLD if k <= i else GREY)
        d.text((q, 602), V[k][0], font=font(19, k == i), fill=GOLD if k == i else GREY, anchor="mm")
    return im


def main():
    S = [slide(i) for i in range(len(V))]
    with tempfile.TemporaryDirectory() as t:
        n = 0
        for i, a in enumerate(S):
            b = S[(i + 1) % len(S)]
            seq = [a] * 30 + [Image.blend(a, b, k / 5) for k in range(1, 5)]       # 10 frames per second
            for f in seq:
                f.save(f"{t}/{n:04d}.png", compress_level=1)
                n += 1
        ff = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", "10", "-i", f"{t}/%04d.png"]
        subprocess.run(ff + ["-vf", "scale=960:-1,split[a][b];[a]palettegen=max_colors=160[p];[b][p]paletteuse=dither=none:diff_mode=rectangle", str(OUT / "design_journey.gif")], check=True)
    S[-1].save(OUT / "design_journey.png")
    grid = Image.new("RGB", (W * 2, H * 3))
    for i, s in enumerate(S):
        grid.paste(s, (W * (i % 2), H * (i // 2)))
    return grid


if __name__ == "__main__":
    main()
