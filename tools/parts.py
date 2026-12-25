"""Part data of the newest design (v0.12), shared by bom.py and drawings.py. Mesh names are those in meshes/."""
# mesh: (name, group, material, walls, infill %, other option). Walls None: no setting fixed in the design yet.
PRINTED = {
    "pelvis": ("Pelvis", "legs", "PETG", 5, 60, ""),
    "hip_ring_r": ("Hip bearing ring", "legs", "PETG", 4, 40, ""),
    "yaw_link_r": ("Hip yaw link, print on its side", "legs", "PETG", 6, 100, ""),
    "roll_cap_r": ("Hip roll cap", "legs", "PETG", 6, 100, "PA12 SLS"),
    "roll_crank_r": ("Hip roll crank", "legs", "PETG", 6, 100, "machined 6061-T6"),
    "roll_link_r": ("Hip roll link", "legs", "PETG", 6, 100, "machined 6061-T6"),
    "hip_fork_r": ("Hip fork, print on its side", "legs", "PETG", 6, 100, "PA12 SLS"),
    "thigh_r": ("Thigh", "legs", "PLA", 4, 40, ""),
    "shin_r": ("Shin", "legs", "PETG", 6, 100, ""),
    "crank_a_r": ("Ankle crank", "legs", "PETG", 6, 100, ""),
    "cross_r": ("Ankle cross", "legs", "PETG", 6, 100, ""),
    "foot_r": ("Foot", "legs", "PETG", 5, 70, ""),
    "foot_pad_r": ("Foot pad", "legs", "TPU", 3, 100, "cut 2 mm rubber sheet"),
    "hip_clip_r": ("Cable clip", "legs and arms", "PETG", 3, 100, "TPU"),
    "chest": ("Chest", "torso", "PETG", 5, 25, ""),
    "chest_plate": ("Chest front plate", "torso", "PETG", 3, 25, ""),
    "chest_hatch": ("Rear hatch", "torso", "PETG", 3, 25, ""),
    "chest_tray": ("Electronics tray", "torso", "PETG", 3, 40, ""),
    "cradle": ("Computer cradle, 103 x 90.5 mm", "torso", "PETG", 4, 40, ""),
    "power_tray": ("Power tray", "torso", "PETG", 4, 40, ""),
    "pod_r": ("Shoulder pod", "torso", "PETG", 5, 40, ""),
    "spindle_r": ("Shoulder spindle", "arms", "PETG", 6, 100, "machined 6061-T6"),
    "armr_shoulder_motor_holder_base": ("Shoulder servo holder", "arms", "PLA", 4, 40, ""),
    "armr_shoulder_rotation_pitch": ("Shoulder pitch bracket (SO-101)", "arms", "PLA", None, None, ""),
    "armr_upper_arm_upper_arm": ("Upper arm, 26 mm shorter", "arms", "PLA", 4, 40, ""),
    "armr_lower_arm_under_arm": ("Forearm, 35 mm shorter", "arms", "PLA", None, None, ""),
    "armr_lower_arm_motor_holder_wrist": ("Wrist servo holder (SO-101)", "arms", "PLA", None, None, ""),
    "armr_wrist_wrist_roll_pitch": ("Wrist bracket (SO-101)", "arms", "PLA", None, None, ""),
    "hand_mount_r": ("Quick-change wrist mount", "arms", "PETG", 4, 40, "PA12 SLS"),
    "hand_key_r": ("Hand coupler", "arms", "PETG", 6, 100, "PA12 SLS"),
    "jaw_palm": ("Jaw palm", "jaw hand", "PETG", 3, 20, "PA12 SLS"),
    "jaw_cover": ("Jaw cover", "jaw hand", "PETG", 4, 40, "PA12 SLS"),
    "jaw_a": ("Jaw finger", "jaw hand", "PETG", 4, 40, "PA12 SLS"),
    "hand_gear_r": ("Pinion, 16 teeth", "jaw hand", "PETG", 6, 100, "PA12 SLS"),
    "ada_palm": ("Three-finger palm", "three-finger hand", "PETG", 3, 15, "PA12 SLS"),
    "ada_cover": ("Three-finger cover", "three-finger hand", "PETG", 5, 50, "PA12 SLS"),
    "ada_rack_pair": ("Rack for two fingers", "three-finger hand", "PETG", 6, 100, "PA12 SLS"),
    "ada_rack_single": ("Rack for one finger", "three-finger hand", "PETG", 6, 100, "PA12 SLS"),
    "hand_gear_l": ("Pinion, 14 teeth", "three-finger hand", "PETG", 6, 100, "PA12 SLS"),
    "ada_a_near": ("Finger, near link", "three-finger hand", "PETG", 5, 60, "PA12 SLS"),
    "ada_a_tip": ("Finger, tip link", "three-finger hand", "PETG", 6, 100, "PA12 SLS"),
    "ada_a_pad": ("Fingertip pad", "three-finger hand", "TPU 95A", 3, 40, ""),
    "ada_a_crank": ("Finger crank", "three-finger hand", "PETG", 6, 100, "PA12 SLS"),
    "ada_a_rod": ("Finger rod", "three-finger hand", "PETG", 5, 100, "PA12 SLS"),
    "ada_a_bar": ("Finger parallel bar", "three-finger hand", "PETG", 5, 100, "PA12 SLS"),
    "collar": ("Neck collar", "head", "PETG", 4, 25, ""),
    "neck_yoke": ("Neck yoke", "head", "PETG", 4, 40, ""),
    "neck_ring": ("Neck bearing ring", "head", "PETG", 4, 100, ""),
    "tilt_horn": ("Tilt bracket, servo side", "head", "PETG", 4, 60, ""),
    "tilt_pivot": ("Tilt bracket, bearing side", "head", "PETG", 4, 60, ""),
    "robu_head_robu_08_head": ("Head shell, depth camera", "head", "PLA", None, None, ""),
    "robu_head_robu_09_head_back_cover": ("Head back cover", "head", "PLA", None, None, ""),
    "robu_head_robu_10a_face_dual_round": ("Face plate", "head", "PLA", None, None, ""),
    "camera_shelf": ("Camera shelf", "head", "PETG", 4, 50, ""),
    "robu_head_robu_12_crest": ("Crest", "head", "PLA", None, None, ""),
    "dock": ("Desk dock", "dock", "PLA", None, None, ""),
    "dock_sled": ("Dock electronics sled", "dock", "PLA", None, None, ""),
}
DENSITY = {"PETG": 1.27, "PLA": 1.24, "TPU": 1.21, "TPU 95A": 1.21}
# g/cm3 of the finished print where the design sets one
PRINT_DENSITY = {"chest": 1.087, "chest_hatch": 1.072, "chest_plate": 0.891, "chest_tray": 1.086, "dock": 0.723, "hip_fork_r": 1.278,
                 "yaw_link_r": 1.278, "pelvis": 1.167, "robu_head_robu_08_head": 0.723, "armr_shoulder_motor_holder_base": 0.839,
                 "pod_r": 0.982, "thigh_r": 0.414, "armr_upper_arm_upper_arm": 0.416}
DEFAULT_PRINT = (4, 40)      # only used for the weight estimate of parts without a setting


# drawing sets: file, groups of parts. The first five sheets are the whole robots
SETS = [("1_robots", None), ("2_legs", ("legs", "legs and arms")), ("3_torso", ("torso",)), ("4_arms", ("arms",)),
        ("5_jaw_hand", ("jaw hand",)), ("6_three_finger_hand", ("three-finger hand",)), ("7_head_and_dock", ("head", "dock"))]
NUMBER, PAGE = {}, {}
for _file, _groups in SETS[1:]:
    for _i, _k in enumerate(k for k, p in PRINTED.items() if p[1] in _groups):
        NUMBER[_k], PAGE[_k] = len(NUMBER) + 6, (_file, _i + 1)


def base(mesh):
    """Name of the drawn part for any mesh in a robot file: left parts are mirror images of right parts."""
    m = mesh.replace("_mirrored", "")
    for a, b in ((m, ""), (m[:-2] + "_r", m[-2:]), (m.replace("arml_", "armr_"), "arml")):
        if a in PRINTED:
            return a, (a != m) or mesh.endswith("_mirrored")
    return None, False
