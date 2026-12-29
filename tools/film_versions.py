"""Films versions of learning_v2 next to each other from the front, all walking at 8 cm/s. Needs ffmpeg.

    MUJOCO_GL=egl python tools/film_versions.py out.mp4 "Version 3=learning/learning_v2/pretrained/versions/3_copied.npz" "Version 5=..."
"""
import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
if len(sys.argv) < 3:
    raise SystemExit(__doc__)
OUT = pathlib.Path(sys.argv[1]).resolve()
WHICH = [(a.split("=")[0], pathlib.Path(a.split("=")[1]).resolve()) for a in sys.argv[2:]]
sys.argv = ["x", "--robot", "humanoid", "--stage", "rough"]
sys.path.insert(0, str(ROOT / "learning"))
os.chdir(ROOT / "learning")
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import config as C
import methods
from sim import Walker

W, H, BAR, FPS, SECONDS = 480, 640, 80, 25, 12
INK, GREY, RED = (29, 39, 51), (107, 107, 107), (200, 40, 30)
font = lambda s, b=True: ImageFont.truetype("DejaVuSans-Bold.ttf" if b else "DejaVuSans.ttf", s)
old, _, _ = methods.load("corrected", None)
clips = []
for title, path in WHICH:
    w = Walker(old, False, C.HANDS, C.SHORT_ARMS)
    w.new_policy, w.method, w.delay = methods.RewardsPolicy(path), "rewards", .01 / C.SIM_DT
    w.setup(seed=0)
    w.reset()
    r, cam, opt = mujoco.Renderer(w.m, H, W), mujoco.MjvCamera(), mujoco.MjvOption()
    opt.geomgroup[3] = opt.sitegroup[5] = 0
    cam.azimuth, cam.elevation, cam.distance = 90, -4, 1.45
    roll, frames, n = [], [], 0
    while w.time < SECONDS + 4:
        w.command(.08, 0, 0)
        w.step()
        n += 1
        if w.time <= 4:                            # it walks steadily after 4 s
            continue
        a, x, y, z = w.d.qpos[3:7]
        roll.append(np.degrees(2 * (x * z - a * y)))
        if n % 2 == 0:
            cam.lookat[:] = [w.d.qpos[0] if not frames else cam.lookat[0] + .03 * (w.d.qpos[0] - cam.lookat[0]), w.d.qpos[1], .40]
            r.update_scene(w.d, cam, opt)
            frames.append(r.render().copy())
    r.close()
    clips.append((title, np.std(roll) * 2.83, frames))
    print(title, f"rolls {clips[-1][1]:.1f} degrees")
full = W * len(clips), H + BAR
bar = Image.new("RGB", (full[0], BAR), "white")
D = ImageDraw.Draw(bar)
for k, (title, deg, _) in enumerate(clips):
    D.text((k * W + 20, 12), title, font=font(24), fill=INK)
    D.text((k * W + 20, 44), "rolls side to side ", font=font(18, False), fill=GREY)
    D.text((k * W + 200, 42), f"{deg:.0f}°", font=font(21), fill=RED if deg > 5 else INK)
bar = np.array(bar)
p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{full[0]}x{full[1]}", "-r", str(FPS), "-i", "-",
                      "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "21", "-movflags", "+faststart", str(OUT)], stdin=subprocess.PIPE)
for fr in zip(*[c[2] for c in clips]):
    p.stdin.write(np.vstack([bar, np.hstack(fr)]).tobytes())
p.stdin.close()
raise SystemExit(p.wait())
