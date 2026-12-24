p='README.md'; s=open(p,encoding='utf-8',newline='').read(); nl='\r\n' if '\r\n' in s else '\n'; s=s.replace('\r\n','\n')
I='docs/images/versions/v0.9/'
def one(a,b):
    global s
    assert s.count(a)==1,(s.count(a),a[:60]); s=s.replace(a,b)
one('''twist-lock, so the same parts grow from a desk companion into a full humanoid:

| Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|
| ![](docs/images/desk_companion.png) | ![](docs/images/desk_bimanual.png) | ![](docs/images/biped.png) | ![](docs/images/humanoid.png) |
| Robu head on the dock | + torso and two SO-101 arms | Robu on two SO-101 legs | legs + torso + arms + Robu |
''',f'''twist-lock, so the same parts grow from a desk companion into a full humanoid. **Newest version: v0.9**

| Desk companion | Desk bimanual | Biped | Humanoid |
|:---:|:---:|:---:|:---:|
| ![Desk companion]({I}desk_companion.png) | ![Desk bimanual]({I}desk_bimanual.png) | ![Biped]({I}biped.png) | ![Humanoid]({I}humanoid.png) |
| Robu head on the dock | + torso and two arms | Robu on two legs | legs + torso + arms + Robu |
''')
one('## Design versions\n',f'''## What is new in v0.9

| Chest and shoulders | Back | Hip crank |
|:---:|:---:|:---:|
| ![]({I}detail_chest_shoulders.png) | ![]({I}detail_back.png) | ![]({I}detail_hip_crank.png) |
| Tapered chest, shoulder pods on bearings, round neck | Hatch with one screw, holes for switch, fuse and charge plug | 2.1:1 crank from the same servo |

| Knee and ankle | Adaptive three-finger hand | Parallel jaw |
|:---:|:---:|:---:|
| ![]({I}detail_knee_ankle.png) | ![]({I}detail_three_finger_hand.png) | ![]({I}detail_parallel_jaw.png) |
| STS3250 knee, two servos share the ankle | Opens 0 to 82 mm, wraps round objects | Opens 1 to 54 mm, same quick-change wrist |

### Simulated in MuJoCo

Humanoid, no balance control. Weights and friction are estimates, and nothing has been built yet.

| Test | v0.8 | v0.9 |
|---|---|---|
| Stand, squat 60 mm | stays up | stays up |
| Squat 100 mm | knee range too small | stays up |
| Stand on one foot, 2 s | stays up | stays up |
| Step in place, 4 s per two steps | stays up | stays up |
| Step in place, 2.8 s per two steps | falls | falls |

The v0.9 biped stands and squats 60 mm. It cannot yet reach a balanced one-foot pose, so it cannot step.

### Main bought parts (humanoid)

| Part | Quantity | Used for |
|---|---:|---|
| Feetech STS3215-C018, 12 V, 30 kg cm (not the 7.4 V C001) | 22 | all other joints and both hands |
| Feetech STS3250, 12 V, 50 kg cm | 2 | knees |
| 9 g micro servo | 1 | neck |
| Bearing 6806-2RS, 30 x 42 x 7 mm | 5 | hips, shoulders, neck |
| Flanged bearing F694ZZ with M4 x 12 screw | 12 | ankles, hip roll |
| Bearing 693ZZ with M3 x 18 screw | 4 | hip crank links |
| M3 rod with two ball rod ends, 133 and 81.8 mm between centres | 2 + 2 | ankles |
| Extension spring, 1.1 N/mm, 40 mm free | 2 | shoulders |
| DC-DC converter, 9 to 13 V in, 12 V 20 A out | 1 | a full 3S pack (12.6 V) is above the 12 V limit of the STS3250 |
| 3S battery, Raspberry Pi 5, bus hub, ESP32, camera, round displays | 1 each | electronics |

Case screws differ: 2.0 mm self-tapping for the STS3215, M2 machine screws for the STS3250.
Cable list: [docs/wiring_v0.9.md](docs/wiring_v0.9.md). The Pi still needs its own 5 V supply, which has no place in the model yet.

## Design versions
''')
one('| **v0.8** | ![](',f'| **v0.9** | ![]({I}desk_companion.png) | ![]({I}desk_bimanual.png) | ![]({I}biped.png) | ![]({I}humanoid.png) |\n| **v0.8** | ![](')
one('| v0.8 | `meshes/v0.8/`','| v0.9 | `meshes/v0.9/` | `ronin_<stack>_v0.9_scene.xml` | Hip crank, STS3250 knees, new chest, shoulders and neck, adaptive hand, wiring and power ([notes](ronin_stacks/meshes/v0.9/VERSION.md)) |\n| v0.8 | `meshes/v0.8/`')
one('--mjcf=ronin_humanoid_v0.8_scene.xml','--mjcf=ronin_humanoid_v0.9_scene.xml')
one('## The stacks\n','## The stacks\n\n> From here on, joint names, limits and collision shapes describe the original v0.7.3r files.\n')
open(p,'w',encoding='utf-8',newline='').write(s.replace('\n',nl))
import re,os
bad=[x for x in re.findall(r'\]\((docs/[^)]+|ronin_stacks/[^)]+)\)',s) if not os.path.exists(x)]; print('README ok, broken links:',bad)
