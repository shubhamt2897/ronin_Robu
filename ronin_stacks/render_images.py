"""Render the README pictures: each stack in its default keyframe, visual and collision view.

    python ronin_stacks/render_images.py        # writes docs/images/<stack>.png and <stack>_collision.png
"""

from pathlib import Path

import mujoco
from PIL import Image

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "docs" / "images"
STACKS = ["desk_companion", "desk_bimanual", "biped", "humanoid"]

if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    for st in STACKS:
        m = mujoco.MjModel.from_xml_path(str(HERE / f"ronin_{st}_scene.xml"))
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        with mujoco.Renderer(m, 720, 540) as r:
            cam = mujoco.MjvCamera()
            top = d.geom_xpos[:, 2].max()
            cam.lookat[:] = [0, 0, top * 0.5]
            cam.distance, cam.azimuth, cam.elevation = 0.45 + 1.3 * top, 125, -12
            for tag, collision in (("", False), ("_collision", True)):
                opt = mujoco.MjvOption()
                opt.geomgroup[3] = collision   # collision primitives
                opt.geomgroup[2] = not collision  # visual meshes
                r.update_scene(d, cam, opt)
                Image.fromarray(r.render()).save(OUT / f"{st}{tag}.png")
        print(f"{st}: done")
