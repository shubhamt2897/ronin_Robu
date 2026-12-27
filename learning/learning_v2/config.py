"""The robot and its servos, for the training from rewards. What each stage changes is in the stage scripts."""
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
# "biped" (legs and pelvis, trained first) or "humanoid": --robot humanoid on every script
ROBOT = sys.argv[sys.argv.index("--robot") + 1] if "--robot" in sys.argv[:-1] else os.environ.get("RONIN_ROBOT", "biped")
BIPED = ROBOT == "biped"
VERSION = "v0.12.3"
STAND = HERE / f"stand_{ROBOT}.npz"          # standing pose of the design. The only pose that is given
START_Z = 0.00067                            # m, puts the soles on the floor


def robot_file(hands=None):
    folder = HERE.parent.parent / "ronin_stacks" / VERSION
    return folder / (f"ronin_biped_{VERSION}_scene.xml" if BIPED else f"ronin_humanoid_{VERSION}_{hands or 'jaw'}_scene.xml")


# stall: most torque (N m), a hard limit. rated: what the servo can hold for long (N m)
C018 = dict(stall=2.94, rated=0.98)          # Feetech STS3215-C018, 12 V
STS3250 = dict(stall=4.90, rated=1.57)       # Feetech STS3250, 12 V
SERVOS = {
    "hip_yaw":   dict(**C018, gear=1.0),
    "hip_roll":  dict(**C018, gear=1.9525),  # crank, smallest leverage over its range
    "hip_pitch": dict(**C018, gear=1.0),
    "knee":      dict(**STS3250, gear=1.0),
    "ankle_A":   dict(**C018, gear=1.0),
    "ankle_B":   dict(**C018, gear=1.0),
    "shoulder_lift": dict(**C018, gear=1.0),
}
TWO_KNEE_SERVOS = dict(torque=1.9, thigh_mass=0.110)
SERVO_STIFFNESS = 0.25                       # position gain compared with the robot file

SIM_DT = 0.002                               # s, physics step
CONTROL_DT = 0.02                            # s, the policy runs at 50 Hz
CMD_SLEW = (0.15, 0.10, 0.8)                 # the requested speed changes at most this fast (per second)
ACTION_CLIP = 2.0
MAX_TILT = 0.80                              # rad, more than this counts as a fall
RANDOM = dict(body_shift=0.012,              # m, error of the centre of mass
              noise=dict(gyro=0.10, gravity=0.02, joint_pos=0.006, joint_vel=0.25))

# left-right mirror image: the other leg, and the two ankle rods change places
MIRROR_ACT = (np.array([6, 7, 8, 9, 11, 10, 0, 1, 2, 3, 5, 4]), np.array([-1, -1, -1, -1, 1, 1] * 2, float))
