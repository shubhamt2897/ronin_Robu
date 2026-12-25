"""Left and right in the robot files.

Up to v0.12.2 the files say "right" for the robot's own left side. Since v0.12.3 the names are the robot's own sides.
All programs here use the robot's own sides, so older files are translated while they are loaded.
Only names change, never a shape, a joint order or a servo ID. The names of the STL files stay as they are.
"""
import re

import mujoco

OLD = ("v0.11", "v0.12", "v0.12.1", "v0.12.2")
_LONG = {"right": "left", "left": "right"}
_SHORT = {"r": "l", "l": "r", "R": "L", "L": "R"}
_NOT = {"mesh", "file", "material", "class", "childclass", "texture", "meshdir"}      # these name files and looks


def swap_name(n):
    """right_knee -> left_knee, foot_r -> foot_l, link_pins_r_0 -> link_pins_l_0"""
    long = re.match(r"(right|left)(?=_)", n)
    if long:
        return _LONG[long[1]] + n[long.end():]
    return re.sub(r"_([rlRL])(?=_|$)", lambda m: "_" + _SHORT[m[1]], n)


def swap_text(xml):
    """A whole robot file with left and right exchanged."""
    def attr(m):
        return m[0] if m[2] in _NOT else f'{m[1]}{m[2]}="{swap_name(m[3])}"'

    def tag(m):
        return m[0] if m[0].startswith(("<mesh ", "<mujoco ", "<!--")) else re.sub(r'(\s)([\w]+)="([^"]*)"', attr, m[0])
    return re.sub(r"<[^>]+>", tag, xml)


def load(path, version):
    """Robot file as MjSpec, with the robot's own left and right in every version."""
    if version not in OLD:
        return mujoco.MjSpec.from_file(str(path))
    xml = swap_text(path.read_text(encoding="utf-8"))
    return mujoco.MjSpec.from_string(xml.replace('meshdir="meshes"', f'meshdir="{(path.parent / "meshes").as_posix()}"'))
