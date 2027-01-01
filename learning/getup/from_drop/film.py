"""python film.py RUN.npz KEY OUT.mp4 "title" "subtitle" [seed]     20 drops chosen by lot (first 20 of a shuffled list), falls included."""
import sys; sys.path.insert(0, '/home/claude/imit'); import subprocess, numpy as np, mujoco, side as S
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial.transform import Rotation as R
m, d = S.m, S.d; m.vis.headlight.ambient[:] = .35; m.vis.headlight.diffuse[:] = .55; z = np.load(sys.argv[1]); F, won = z['f' + sys.argv[2]], z['w' + sys.argv[2]]; out, ti, su = sys.argv[3:6]
J = np.random.default_rng(int(sys.argv[6]) if len(sys.argv) > 6 else 0).permutation(len(F))[:20]; print('shown', sorted(J.tolist()), 'stand', int(won[J].sum()), flush=True); w, h = 320, 216; W, H = 5 * w, 4 * h + 64; ft = lambda s: ImageFont.truetype(S.F.path, s); ren = mujoco.Renderer(m, h, w)
p = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', '12.5', '-i', '-', '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', out], stdin=subprocess.PIPE); look = [F[j, 0, :2].copy() for j in J]; az = []
for j in J: v = R.from_quat(F[j, -1, 3:7], scalar_first=True).apply([0, -1, 0]); az.append(np.degrees(np.arctan2(v[1], v[0])) + 125)
n = F.shape[1]
for t in [0] * 19 + list(range(0, n, 2)) + [n - 1] * 19:
    im = Image.new('RGB', (W, H), (255, 255, 255)); D = ImageDraw.Draw(im); D.text((14, 8), ti, fill=(30, 50, 90), font=ft(22)); D.text((14, 36), su, fill=(150, 50, 30), font=ft(15))
    for c, j in enumerate(J):
        x0, y0 = (c % 5) * w, 64 + (c // 5) * h; d.qpos[:] = F[j, t]; mujoco.mj_forward(m, d); x = d.xipos[m.body('pelvis').id][:2]; look[c] = look[c] * .88 + x * .12
        S.cam.azimuth, S.cam.elevation, S.cam.distance = az[c], -14, 1.5; S.cam.lookat[:] = [*look[c], .27]; ren.update_scene(d, S.cam, S.opt); ren.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0; ren.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        im.paste(Image.fromarray(ren.render()), (x0, y0)); D.text((x0 + 8, y0 + 6), f'Drop {j}', fill=(30, 50, 90), font=ft(14))
        if t == n - 1: D.text((x0 + w - 92, y0 + 6), 'stands' if won[j] else 'not up', fill=(20, 130, 60) if won[j] else (200, 30, 30), font=ft(15))
    p.stdin.write(np.array(im).tobytes())
    if t == n // 4 * 2: im.save('/tmp/fm.png')
im.save('/tmp/fe.png'); p.stdin.close(); p.wait()
