"""Render every robot of a version in its start pose.

    python ronin_stacks/render_images.py v0.8        # writes docs/images/versions/v0.8/<stack>.png
"""

import argparse
from pathlib import Path

import mujoco
from PIL import Image

from jog import NEWEST, scene

OUT = Path(__file__).resolve().parent.parent / "docs" / "images" / "versions"


def render(stack, version):
    s = mujoco.MjSpec.from_file(str(scene(stack, version)))
    s.visual.global_.offwidth, s.visual.global_.offheight = 1080, 1440
    s.visual.headlight.ambient, s.visual.headlight.diffuse = [.42, .42, .42], [.5, .5, .5]
    if not any(t.type == mujoco.mjtTexture.mjTEXTURE_SKYBOX for t in s.textures):
        sky = s.add_texture()
        sky.name, sky.type, sky.builtin = "sky", mujoco.mjtTexture.mjTEXTURE_SKYBOX, mujoco.mjtBuiltin.mjBUILTIN_FLAT
        sky.rgb1, sky.width, sky.height = [.93, .94, .97], 64, 384
    for t in s.textures:
        if t.type == mujoco.mjtTexture.mjTEXTURE_2D and t.name == "grid":
            t.rgb1, t.rgb2 = [.86, .88, .93], [.78, .80, .87]
    m = s.compile()
    d = mujoco.MjData(m)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)
    with mujoco.Renderer(m, 1440, 1080) as r:
        cam, opt = mujoco.MjvCamera(), mujoco.MjvOption()
        opt.geomgroup[3] = 0
        top = d.geom_xpos[:, 2].max()
        cam.lookat[:] = [0, 0, top * 0.5]
        cam.distance, cam.azimuth, cam.elevation = (0.8 if stack == "desk_bimanual" else 0.45) + 1.3 * top, 125, -12
        r.update_scene(d, cam, opt)
        im = Image.fromarray(r.render()).resize((720, 960), Image.LANCZOS)
    (OUT / version).mkdir(parents=True, exist_ok=True)
    im.save(OUT / version / f"{stack}.png")
    print(f"{version} {stack}: done")


if __name__ == "__main__":
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("version", nargs="?", default=NEWEST)
    a.add_argument("stacks", nargs="*", help="only these, for example: biped")
    a = a.parse_args()
    for st in a.stacks or ["desk_companion", "desk_bimanual", "biped", "humanoid"]:
        try:
            render(st, a.version)
        except SystemExit as e:
            print(e)
