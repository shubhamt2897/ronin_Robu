import re,os
p='README.md'; s=open(p,encoding='utf-8',newline='').read(); nl='\r\n' if '\r\n' in s else '\n'; s=s.replace('\r\n','\n')
O='docs/images/versions/v0.9/'; I='docs/images/versions/v0.9.1/'
def one(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:70]); s=s.replace(a,b)
one(f'''**Newest version: v0.9**

| Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|
| ![Desk companion]({O}desk_companion.png) | ![Desk bimanual]({O}desk_bimanual.png) | ![Biped]({O}biped.png) | ![Humanoid]({O}humanoid.png) |
| Robu head on the dock | + torso and two arms | Robu on two legs | legs + torso + arms + Robu |
''',f'''**Newest version: v0.9.1. Print this one, not v0.9.**

| Desk companion | Desk bimanual | Humanoid |
|:---:|:---:|:---:|
| ![Desk companion]({I}desk_companion.png) | ![Desk bimanual]({I}desk_bimanual.png) | ![Humanoid]({I}humanoid.png) |
| Robu head on the dock | + torso and two arms | legs + torso + arms + Robu |

## How the modules join

Lower the module turned 30 degrees, twist it to face forward, then fit one M3 screw.

![Waist, neck and dock joints]({I}module_joints.gif)

| Joint | Screw goes in from | Stop at the right angle |
|---|---|---|
| Waist: upper body onto legs | right side | yes |
| Neck: head onto chest | behind, above the hatch | yes |
| Dock: head or upper body onto the desk dock | right side | no |
''')
one('- **One robot, four forms.**','- **One robot, three versions.**'); 
s=re.sub(r'Put it on legs and it becomes a biped, then a full humanoid\.','Put it on legs and it becomes a full humanoid.',s)
one('## What is new in v0.9\n','''## What is new in v0.9.1

- The waist and neck screws can now be fitted. In v0.9 they were blocked.
- Lighter print settings for the hip yaw links and shoulder pods.
- Three versions instead of four. The biped is no longer a separate build.

Simulated movement, with no balance control ([video](docs/images/versions/v0.9.1/movement_tests.mp4)):

| Movement | Result |
|---|---|
| Squat 100 mm | stays up |
| Walk forward 210 mm in 12 s | stays up. Falls when stepping faster |
| Pick up, move and put down 200 g | works, also with 200 g in the other hand |
| Hop | about 13 mm at full servo strength, 5 mm at 90 %. Not usable with the 20 A converter |

## What was new in v0.9
''')
one('| **v0.9** | ![](',f'| **v0.9.1** | ![]({I}desk_companion.png) | ![]({I}desk_bimanual.png) | dropped | ![]({I}humanoid.png) |\n| **v0.9** | ![](')
one('| v0.9 | `meshes/v0.9/`','| v0.9.1 | `meshes/v0.9.1/` | `ronin_<stack>_v0.9.1_scene.xml` | Waist and neck screws can be fitted, twist stops, lighter hip links and pods ([notes](ronin_stacks/meshes/v0.9.1/VERSION.md)) |\n| v0.9 | `meshes/v0.9/`')
one('--mjcf=ronin_humanoid_v0.9_scene.xml','--mjcf=ronin_humanoid_v0.9.1_scene.xml')
open(p,'w',encoding='utf-8',newline='').write(s.replace('\n',nl))
print('ok, broken:',[x for x in re.findall(r'\]\(((?:docs|ronin_stacks)/[^)]+)\)',s) if not os.path.exists(x)])
