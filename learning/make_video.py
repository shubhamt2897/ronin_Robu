"""Films the trained policy: images/walk.mp4, images/terrain.mp4 and the two GIFs of the README.

    MUJOCO_GL=egl python make_video.py            # needs ffmpeg. On Windows leave out MUJOCO_GL
    python make_video.py --policy runs/walk1/policy.npz
"""
import argparse
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import config as C
import terrain
from policy import NumpyPolicy, find_policy
from sim import Walker

W, H, FPS = 1280, 720, 25
OUT = C.HERE / "images"


def font(size):
    for f in ("DejaVuSans-Bold.ttf", "arialbd.ttf"):
        try:
            return ImageFont.truetype(f, size)
        except OSError:
            pass
    return ImageFont.load_default(size)


BIG, SMALL = font(24), font(17)


class Film:
    def __init__(self, name):
        self.p = subprocess.Popen(f"ffmpeg -y -loglevel error -f rawvideo -pix_fmt rgb24 -s {W}x{H} -r {FPS} -i - -c:v libx264 -pix_fmt yuv420p "
                                  f"-crf 22 -movflags +faststart".split() + [str(OUT / name)], stdin=subprocess.PIPE)
        self.opt = mujoco.MjvOption()
        self.opt.geomgroup[3] = 0
        self.opt.sitegroup[5] = 0

    def scene(self, policy, title, az, cmds, secs, hands="jaw", short=True, dist=1.45, elev=-10, course=False, height_seen=0.36, **cond):
        w = Walker(policy, False, hands, short)
        w.setup(**cond)
        w.reset()
        cam = mujoco.MjvCamera()
        cam.distance, cam.elevation, cam.azimuth = dist, elev, az
        look, n = np.array([0, 0, height_seen]), 0
        up = w.map[0][::-1, terrain.SIZE // 2] * 1000        # ground height along the way, mm
        with mujoco.Renderer(w.m, H, W) as r:
            while w.time < secs:
                v = [c for c in cmds if c[0] <= w.time][-1]
                w.command(v[1] / 100, 0, np.radians(v[2] if len(v) > 2 else 0))
                w.step()
                n += 1
                if n % 2:
                    continue
                look = .9 * look + .1 * np.r_[w.d.qpos[:2], height_seen]
                cam.lookat[:] = look
                r.update_scene(w.d, cam, self.opt)
                im = Image.fromarray(r.render())
                d = ImageDraw.Draw(im)
                d.rectangle([0, 0, W, 48], fill=(20, 28, 40))
                gone = -w.d.qpos[1]
                t = title
                if course:
                    part = [c for c in terrain.COURSE if c[0] <= gone + 0.05][-1] if gone > 0 else terrain.COURSE[0]
                    t = {None: "Flat start", "bumps": "Rough ground", "steps": "Small steps", "hills": "Hills"}[part[1]]
                    if part[1]:
                        t += f", up to {cond['height'] * part[2]:.0f} mm"
                    self.profile(d, up, gone)
                d.text((16, 10), t, font=BIG, fill="white")
                d.text((W - 160, 10), f"{w.vel_avg[0] * 100:4.1f} cm/s", font=BIG, fill=(120, 200, 255))
                self.p.stdin.write(im.tobytes())
        print(f"{title}: {'FELL' if w.fallen else 'ok'}, walked {-w.d.qpos[1] * 100:.0f} cm", flush=True)
        return w.fallen

    @staticmethod
    def profile(d, up, gone):
        """Strip along the bottom: the ground ahead, drawn 6 times higher than it is, and where the robot is."""
        d.rectangle([0, H - 112, W, H], fill=(20, 28, 40))
        far, x0, x1, base = 2.6, 40, W - 40, H - 34
        s = np.linspace(0, far, 400)
        z = np.interp(s, np.linspace(-terrain.HALF, terrain.HALF, terrain.SIZE), up)
        X, Y = x0 + s / far * (x1 - x0), base - z * 6 * (x1 - x0) / far / 1000
        d.polygon([(x0, base + 6), *zip(X, Y), (x1, base + 6)], fill=(236, 190, 84))
        for (a, k, _), n in zip(terrain.COURSE, ("flat", "rough", "small steps", "hills")):
            q = x0 + a / far * (x1 - x0)
            d.line([q, H - 104, q, base + 6], fill=(110, 122, 150), width=1)
            d.text((q + 6, H - 106), n, font=SMALL, fill=(200, 208, 225))
        q = x0 + np.clip(gone, 0, far) / far * (x1 - x0)
        d.line([q, H - 82, q, base + 6], fill=(120, 200, 255), width=4)
        d.polygon([(q - 9, H - 84), (q + 9, H - 84), (q, H - 70)], fill=(120, 200, 255))
        d.text((x0, H - 24), "Ground under the robot, height drawn 6 times larger", font=SMALL, fill=(150, 160, 185))

    def close(self):
        self.p.stdin.close()
        self.p.wait()


def gif(src, dst, start, secs, speed=1.0, width=480):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-ss", str(start), "-t", str(secs), "-i", str(OUT / src), "-vf",
                    f"setpts=PTS/{speed},fps=10,scale={width}:-1,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                    str(OUT / dst)], check=True)


def main():
    a = argparse.ArgumentParser()
    a.add_argument("--policy")
    a.add_argument("--robot", choices=("humanoid", "biped"), default="humanoid")
    a.add_argument("--version", choices=("v0.12.3", "v0.12.2", "v0.12.1", "v0.12", "v0.11"), default="v0.12.3", help="robot version")
    a.add_argument("--only", choices=["walk", "terrain"])
    a = a.parse_args()
    p = NumpyPolicy(a.policy) if a.policy else find_policy()[0]
    if C.BIPED:
        f = Film("biped.mp4")
        kw = dict(dist=1.0, elev=-12, height_seen=0.24)
        f.scene(p, "Biped, 8 cm/s from the side", 0, [(0, 8)], 7, **kw)
        f.scene(p, "Biped, 14 cm/s from the front", 60, [(0, 14)], 7, **kw)
        f.scene(p, "Biped course", 28, [(0, 12), (18, 0)], 20, course=True, **{**kw, "elev": -18}, ground="course", height=16)
        f.close()
        gif("biped.mp4", "biped.gif", 2, 11, width=560)
        return
    if a.only != "terrain":
        f = Film("walk.mp4")
        f.scene(p, "12 cm/s from the side", 0, [(0, 12)], 7)
        f.scene(p, "12 cm/s from the front", 90, [(0, 12)], 6)
        f.scene(p, "Slow 6, fast 20, stop", 35, [(0, 6), (4, 20), (9, 0)], 11)
        f.close()
        gif("walk.mp4", "walk.gif", 2, 4.5)
    if a.only != "walk":
        f = Film("terrain.mp4")
        f.scene(p, "Course", 28, [(0, 12), (19, 0)], 21, course=True, dist=1.6, elev=-15, height_seen=0.31, ground="course", height=12, seed=3)
        f.close()
        gif("terrain.mp4", "terrain.gif", 2.5, 19, speed=2, width=480)


if __name__ == "__main__":
    main()
