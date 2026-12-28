"""All settings for training Ronin to walk. Change numbers here, not in the other files."""
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
HANDS = "jaw"        # same hand on both arms: "jaw" (parallel jaw) or "three_finger"
# "humanoid", or "biped": legs and pelvis only, without upper body and head. Chosen with --robot biped on every script
ROBOT = sys.argv[sys.argv.index("--robot") + 1] if "--robot" in sys.argv[:-1] else os.environ.get("RONIN_ROBOT", "humanoid")
BIPED = ROBOT == "biped"
# "walk", or "obstacles" for the later training stage with road bumps and platforms, with feet lifted higher. --stage obstacles
STAGE = sys.argv[sys.argv.index("--stage") + 1] if "--stage" in sys.argv[:-1] else os.environ.get("RONIN_STAGE", "walk")
OBSTACLES = STAGE == "obstacles"
ROUGH = STAGE == "rough"      # training on rougher ground and cobblestones. Same walk as "walk"
# Robot version: "v0.12.3" (servos can be assembled), "v0.12.2" (room for thicker cables), "v0.12.1" (Jetson and depth camera), "v0.12" (new hip, shorter arms) or "v0.11". --version v0.11 on every script
VERSION = sys.argv[sys.argv.index("--version") + 1] if "--version" in sys.argv[:-1] else os.environ.get("RONIN_VERSION", "v0.12.3")
V11 = VERSION == "v0.11"
REFERENCE = HERE / f"reference_gait{'' if V11 else '_' + VERSION}{'_biped' if BIPED else ''}{'_obstacles' if OBSTACLES else ''}.npz"
PRETRAINED = HERE / "pretrained" / f"ronin_{VERSION}_{'biped' if BIPED else 'walk'}.npz"
if not PRETRAINED.exists():      # a new version starts from the policy of the one before
    PRETRAINED = HERE / "pretrained" / f"ronin_v0.11_{'biped' if BIPED else 'walk'}.npz"
if ROUGH and (HERE / "pretrained" / f"ronin_{VERSION}_{'biped_' if BIPED else ''}rough.npz").exists():
    PRETRAINED = HERE / "pretrained" / f"ronin_{VERSION}_{'biped_' if BIPED else ''}rough.npz"
START_Z = -0.00733 if V11 else 0.00067      # m, puts the soles on the floor in the design pose

SHORT_ARMS = False       # only for v0.11: True tries 36 cm arms without shoulder springs. v0.12 has them built in
SHORT_ARMS_SHARE = 0.5 if V11 else 0.0      # share of the v0.11 robots in training that have the short arms


def robot_file(hands=None, short=None):
    folder = HERE.parent / "ronin_stacks" / VERSION
    if BIPED:
        return folder / f"ronin_biped_{VERSION}_scene.xml"
    short = (SHORT_ARMS if short is None else short) and V11
    return folder / f"ronin_humanoid_{VERSION}_{hands or HANDS}{'_short_arms' if short else ''}_scene.xml"

# ---------------------------------------------------------------- servos
# stall: most torque at zero speed (N m), rated: what the servo can hold for long (N m).
# The drop in torque with speed is the joint damping in the robot file, so it is always active.
C018 = dict(stall=2.94, rated=0.98)      # Feetech STS3215-C018, 12 V
STS3250 = dict(stall=4.90, rated=1.57)   # Feetech STS3250, 12 V
SERVOS = {                               # joint: servo, and the leverage already in the design
    "hip_yaw":   dict(**C018, gear=1.0),
    "hip_roll":  dict(**C018, gear=1.9525),   # crank, smallest leverage over its range
    "hip_pitch": dict(**C018, gear=1.0),
    "knee":      dict(**STS3250, gear=1.0),
    "ankle_A":   dict(**C018, gear=1.0),
    "ankle_B":   dict(**C018, gear=1.0),
    "shoulder_lift": dict(**C018, gear=1.0),
}
# Two STS3250 on each knee: twice the torque, 5 % lost between them, 110 g more in each thigh.
TWO_KNEE_SERVOS = dict(torque=1.9, thigh_mass=0.110)
# Average load above this for a whole walk means the servo will overheat.
LOAD_LIMIT = 1.0

# ---------------------------------------------------------------- timing
SIM_DT = 0.002       # s, physics step
CONTROL_DT = 0.02    # s, the policy runs at 50 Hz
EPISODE_S = 16.0

# ---------------------------------------------------------------- commands (robot frame)
VX = (-0.05, 0.22)   # m/s forward
VY = (-0.04, 0.04)   # m/s to the robot's left
YAW = (-0.30, 0.30)  # rad/s to the left
CMD_SLEW = (0.15, 0.10, 0.8)   # the command changes at most this fast (per second)
STAND_SHARE = 0.12   # share of commands that ask the robot to stand still
BACK_SHARE = 0.20    # share of commands from slow forward to backwards
START_STANDING = 0.35   # share of episodes that begin standing still

LEAN = 0.07 if V11 and not BIPED else 0.0      # rad (4 degrees), only v0.11 leans forward, as its legs start in front of the weight

FOOT_LIFT = 0.050 if OBSTACLES else 0.025    # m, how high the swinging foot is lifted

# ---------------------------------------------------------------- policy output
ACTION_SCALE = 0.25  # rad added to the reference gait when the policy output is 1
ACTION_SMOOTH = 0.35 # share of a new correction that is applied each step (1 = no smoothing)
SERVO_STIFFNESS = 0.25   # position gain compared with the robot file. The file's value is so stiff that an error
                         # of 0.2 degrees gives full torque. Lower the servo's P setting to match on the real robot.
ACTION_CLIP = 2.0

# ---------------------------------------------------------------- rewards
# The torque limit itself is not a reward: MuJoCo cuts every servo at its stall torque, as a hard gate.
# The torque costs below only keep the *average* load down, because a servo overheats above its rated torque.
# False trains with the gate and the walking rewards alone.
TORQUE_COSTS = True
# Style comes first. Speed only has to be roughly right.
REWARD = dict(
    # walking style
    upright=2.0,          # body straight up
    steady_body=0.6,      # no bouncing, rocking or twisting
    natural_joints=2.0,   # hips, knees and ankles move like the planned human-like gait
    step_timing=1.2,      # left and right foot take turns, no hopping or shuffling
    foot_clearance=1.0,   # the swinging foot is lifted clear of the floor
    feet_flat=0.4,        # feet land flat and point forward
    height=0.5,           # no crouching
    # standard: follow the velocity command, deliberately smaller than the style terms together
    speed=2.0,
    turning=0.7,
    alive=0.5,
    # torque costs, see TORQUE_COSTS
    overload=-1.2,        # load above the rated torque, any servo
    heat=-0.20,           # average squared load
    near_stall=-0.5,      # pushing at the torque limit
    # standard costs
    jerky=-0.06,          # changes between policy outputs
    correction=-0.015,    # size of the change to the reference gait
    joint_shake=-0.003,   # joint speeds beyond the planned gait
    foot_slip=-1.8,      # sliding feet
    hard_landing=-0.3,
    feet_close=-1.0,      # feet about to touch each other
    fall=-100.0,
)

if not TORQUE_COSTS:
    REWARD.update(overload=0.0, heat=0.0, near_stall=0.0)

# ---------------------------------------------------------------- what is varied in training
RANDOM = dict(
    friction=(0.45, 1.1),
    body_mass=(-0.10, 0.35),      # kg on the torso
    body_shift=0.012,             # m, centre of mass error
    strength=(0.80, 1.0),         # stall torque, for example with a half-empty battery
    stiffness=(0.7, 1.3),         # servo position gain
    joint_zero=0.0175,            # rad, wrong zero position (1 degree)
    delay=(0, 10),                # physics steps before a new target arrives (0 to 20 ms)
    slope=0.070,                  # rad (4 degrees), any direction
    terrain=dict(flat=0.45, bumps=0.2, steps=0.2, hills=0.15),      # share of robots on each ground
    terrain_mm=dict(bumps=12, steps=12, hills=30),                  # greatest height
    push=0.18,                    # m/s sudden push
    push_every=(3.0, 7.0),        # s
    noise=dict(gyro=0.10, gravity=0.02, joint_pos=0.006, joint_vel=0.25),
)
if OBSTACLES:
    RANDOM.update(terrain=dict(flat=0.25, bumps=0.1, steps=0.1, hills=0.1, road_bump=0.25, platform=0.2),
                  terrain_mm=dict(bumps=12, steps=12, hills=30, road_bump=30, platform=30), slope=0.05)
if ROUGH:
    RANDOM.update(terrain=dict(flat=0.20, bumps=0.20, steps=0.20, hills=0.15, cobbles=0.25),
                  terrain_mm=dict(bumps=25, steps=25, hills=50, cobbles=12))
REWARD_SCALE = 0.05   # keeps the numbers small for PPO
MAX_TILT = 0.80      # rad, more than this counts as a fall

# ---------------------------------------------------------------- PPO (Stable-Baselines3)
PPO = dict(
    n_steps=32, batch_size=2048, n_epochs=5, gamma=0.985, gae_lambda=0.95, clip_range=0.2,
    ent_coef=0.0015, vf_coef=0.8, max_grad_norm=1.0, target_kl=0.03,
)
LEARNING_RATE = (5e-4, 1e-4)   # start, end
NET = dict(pi=[256, 128], vf=[256, 256])
LOG_STD = -2.1   # exploration, kept constant: 0.12 x 0.25 rad. Larger shakes the servos and it only learns to fall.
                 # Left free, PPO shrinks it to almost nothing and stops learning.
