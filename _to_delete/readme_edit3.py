import re,os
p='README.md'; s=open(p,encoding='utf-8',newline='').read(); nl='\r\n' if '\r\n' in s else '\n'; s=s.replace('\r\n','\n')
O='docs/images/versions/v0.9.1/'; I='docs/images/versions/v0.10/'
def one(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:70]); s=s.replace(a,b)
one('**Newest version: v0.9.1. Print this one, not v0.9.**','**Newest version: v0.10.**\n\n> Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. This is not open source: you may look, but not copy, change, build or sell it without written permission. See [LICENSE](LICENSE).')
a=s.index('| Desk companion | Desk bimanual | Humanoid |'); b=s.index('## How the modules join')
s=s[:a]+f'''| Desk companion | Desk bimanual | Humanoid |
|:---:|:---:|:---:|
| ![Desk companion]({I}desk_companion.png) | ![Desk bimanual]({I}desk_bimanual.png) | ![Humanoid]({I}humanoid.png) |
| Robu head on the dock | + torso and two arms | legs + torso + arms + Robu |

## See it move

Simulated in MuJoCo, without balance control. Nothing has been built yet.
Full videos: [all movements]({I}movement_tests.mp4), [how the modules join]({I}module_joints.mp4).

| Head: left, right, up, down | Pick and place 200 g |
|:---:|:---:|
| ![Head movement]({I}head_movement.gif) | ![Pick and place]({I}pick_200g.gif) |

| Squat 100 mm | Walk forward |
|:---:|:---:|
| ![Squat]({I}squat.gif) | ![Walk]({I}walk.gif) |

'''+s[b:]
one(f'![Waist, neck and dock joints]({O}module_joints.gif)',f'![Waist, neck and dock joints]({I}module_joints.gif)')
one('## What is new in v0.9.1\n',f'''## What is new in v0.10

| New neck | Chest and shoulders | Back |
|:---:|:---:|:---:|
| ![]({I}detail_neck.png) | ![]({I}detail_chest_shoulders.png) | ![]({I}detail_back.png) |

- The head sits 25 mm lower and can now nod: 25 degrees down, 20 degrees up, and still 90 degrees left and right.
- Two bus servos with position feedback replace the 9 g neck servo and its gears.
- Lower inner shoulders on the chest and slanted lower sides on the head, so nothing touches over the whole range.
- Part list and neck assembly steps: [notes](ronin_stacks/meshes/v0.10/VERSION.md)

## What was new in v0.9.1
''')
one('walking for the biped and humanoid and','walking for the humanoid and')
one('### Main bought parts (humanoid)','### Main bought parts (humanoid, v0.10)')
one('| 9 g micro servo | 1 | neck |','| Feetech SCS0009, 6 V, 2.3 kg cm (or Waveshare SC09) | 2 | neck: turn and tilt. Never connect them to 12 V |')
one('| Bearing 693ZZ with M3 x 18 screw | 4 | hip crank links |','| Bearing 693ZZ with M3 screw | 5 | hip crank links (M3 x 18), head tilt (M3 x 12) |')
one('Cable list: [docs/wiring_v0.9.md](docs/wiring_v0.9.md). The Pi still needs its own 5 V supply, which has no place in the model yet.','Cable list: [docs/wiring_v0.10.md](docs/wiring_v0.10.md). The Pi (5 V) and the neck servos (6 V) still need their own supplies, which have no place in the model yet.')
one('| **v0.9.1** | ![](',f'| **v0.10** | ![]({I}desk_companion.png) | ![]({I}desk_bimanual.png) | dropped | ![]({I}humanoid.png) |\n| **v0.9.1** | ![](')
one('| v0.9.1 | `meshes/v0.9.1/`','| v0.10 | `meshes/v0.10/` | `ronin_<stack>_v0.10_scene.xml` | Shorter neck, head can nod, two bus servos in the neck ([notes](ronin_stacks/meshes/v0.10/VERSION.md)) |\n| v0.9.1 | `meshes/v0.9.1/`')
one('--mjcf=ronin_humanoid_v0.9.1_scene.xml','--mjcf=ronin_humanoid_v0.10_scene.xml')
one('├── README.md                      <- this file\n','├── README.md                      <- this file\n├── LICENSE                        <- all rights reserved\n├── THIRD_PARTY_NOTICES.md         <- parts from other projects (Apache-2.0)\n')
one('## Credits\n','''## License

Copyright (c) 2026 Shubham Pradip Tangadpalliwar. All rights reserved. No copying, changing, building,
selling or other use without written permission. The full terms are in [LICENSE](LICENSE).

The parts below come from other projects and keep their own Apache-2.0 licence. The list is in
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Credits
''')
open(p,'w',encoding='utf-8',newline='').write(s.replace('\n',nl))
print('ok, broken:',[x for x in re.findall(r'\]\(((?:docs|ronin_stacks|LIC|THIRD)[^)]*)\)',s) if not os.path.exists(x)])
