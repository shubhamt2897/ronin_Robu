"""Pictures or a film of the found stages.  MUJOCO_GL=egl python show.py out.png|out.mp4 kneel stand"""
import subprocess, sys
import mujoco, numpy as np
from PIL import Image
import env as G, stage as S
out, F = sys.argv[1], []
for f in sys.argv[2:]:                      # stages, for example kneel stand, or files with frames from mpc.py
    if f.endswith(".npz"):
        F += list(np.load(f)["frames"]) + [np.load(f)["frames"][-1]] * 12
        continue
    s, i = S.play(f.rstrip("0123456789"), np.load(G.HERE / f"{f}.npz")["x"], True)
    print(f, "score %.2f" % s, "works" if i["ok"] else "does not work", "| highest torque, Nm", dict(zip(G.ACT, i["load"].max(0).round(1).tolist())))
    F += list(i["frames"])
F = np.array(F)
s0 = G.side_names.load(G.C.robot_file(None), G.C.VERSION); sky = s0.add_texture(); sky.name, sky.type, sky.builtin = "sky", mujoco.mjtTexture.mjTEXTURE_SKYBOX, mujoco.mjtBuiltin.mjBUILTIN_FLAT
sky.rgb1, sky.rgb2, sky.width, sky.height = [.93, .94, .97], [.93, .94, .97], 64, 384
m = s0.compile(); d = mujoco.MjData(m)          # with the pictures
film = out.endswith("mp4"); W, H = (640, 480) if film else (300, 260)
m.vis.global_.offwidth, m.vis.global_.offheight = W, H
ren, opt, cam = mujoco.Renderer(m, H, W), mujoco.MjvOption(), mujoco.MjvCamera()
ren.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = ren.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
opt.geomgroup[3] = opt.sitegroup[5] = 0
cam.azimuth, cam.elevation, cam.distance = 25, -10, 1.7
def shot(q):
    d.qpos[:] = q; mujoco.mj_forward(m, d); cam.lookat[:] = [q[0], q[1], .28]; ren.update_scene(d, cam, opt); return ren.render().copy()
if film:
    p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", "25", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", out], stdin=subprocess.PIPE)
    [p.stdin.write(shot(q).tobytes()) for q in F]; p.stdin.close(); p.wait()
else:
    k = np.linspace(0, len(F) - 1, 10).astype(int)
    a = [shot(F[j]) for j in k]
    Image.fromarray(np.vstack([np.hstack(a[:5]), np.hstack(a[5:])])).save(out)
