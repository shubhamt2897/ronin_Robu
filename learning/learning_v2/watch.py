"""Watch or test a trained policy in plain MuJoCo, on any PC, without a graphics card.

    python watch.py --run biped_1_flat                  # live window
    python watch.py --run biped_1_flat --speed 0.12 --delay 40 --ground rough --height 15
    python watch.py --run biped_1_flat --test           # table: how often it stays up at each delay

Keys in the window: arrows change speed and turning, space pushes, backspace starts again.
Training runs in mjlab (MuJoCo Warp). This uses the normal MuJoCo and the full robot, so it is also a check that the walk
does not depend on one simulator.
"""
import argparse
import time

import mujoco
import numpy as np

import config as C
import side_names
from cobbles import cobbles
from model import ARM_ACT, LEG_ACT, Slices, arm_targets, sensors, soften
from robot_io import ACTION_SCALE, HISTORY, MAX_LAG_STEPS, SMOOTH, Policy, frame, stand_pose

HALF, N, TOP = 3.0, 121, 0.10                 # uneven patch: half size in m, points per side (5 cm apart), highest point in m


def ground_map(kind, mm, seed):
    rng, h = np.random.default_rng(seed), mm / 1000
    if kind == "rough":
        z = rng.uniform(0, h, (N, N))
    elif kind == "steps":                     # tiles of 30 cm at different heights
        z = np.kron(rng.uniform(0, h, (N // 6 + 1, N // 6 + 1)), np.ones((6, 6)))[:N, :N]
    elif kind == "bumps":                     # 30 cm wide bars across the way, one every metre
        y = np.abs(np.linspace(-HALF, HALF, N))[:, None] * np.ones((1, N))
        z = np.where((y > 0.45) & ((y - 0.45) % 1.0 < 0.30), h, 0.0)
    elif kind == "cobbles":                   # rows of 15 cm stones at different heights
        z = cobbles(N, N, rng) * h
    else:
        z = np.zeros((N, N))
    x = np.linspace(-HALF, HALF, N)
    return z * np.clip((np.hypot(*np.meshgrid(x, x)) - 0.20) / 0.10, 0, 1)      # level where it starts


class Robot:
    def __init__(self, policy, ground="flat", height=0.0):
        s = side_names.load(C.robot_file(), C.VERSION)
        s.geom("floor").size = [0, 0, 0.05]
        if ground != "flat":
            h = s.add_hfield()
            h.name, h.nrow, h.ncol, h.size, h.userdata = "uneven", N, N, [HALF, HALF, TOP, 0.05], np.zeros(N * N)
            g = s.worldbody.add_geom()
            g.name, g.type, g.hfieldname, g.rgba = "uneven", mujoco.mjtGeom.mjGEOM_HFIELD, "uneven", [.55, .65, .75, 1]
            g.contype, g.conaffinity = 1, 1                 # the robot file switches contact off by default
            s.geom("floor").pos = [0, 0, -0.2]
        sensors(s)
        s.option.timestep = C.SIM_DT
        self.m = m = s.compile()
        soften(m)
        self.d, self.policy, self.ground, self.height = mujoco.MjData(m), policy, ground, height
        self.leg, self.arm = (np.array([m.actuator(a).id for a in A], int) for A in (LEG_ACT, ARM_ACT))
        t = Slices(m)
        self.i_angle, self.i_speed = (t.many([f"{k}_{a}" for a in LEG_ACT]) for k in ("angle", "speed"))
        self.stand = stand_pose()[1]
        self.want, self.delay = np.zeros(3), 10.0
        self.reset()

    def reset(self, seed=0):
        m, d = self.m, self.d
        if self.ground != "flat":
            m.hfield_data[:] = (ground_map(self.ground, self.height, seed) / TOP).ravel()
        mujoco.mj_resetDataKeyframe(m, d, 0)
        for n, q in arm_targets().items():
            d.qpos[m.joint(n).qposadr[0]] = q
        d.qpos[2] += 0.004
        mujoco.mj_forward(m, d)
        d.ctrl[:] = d.actuator_length
        self.last, self.smooth, self.cmd = np.zeros(12), np.zeros(12), np.zeros(3)
        self.sent = np.tile(self.stand, (MAX_LAG_STEPS + 2, 1))
        self.history, self.time, self.fallen = None, 0.0, False

    def push(self, speed, angle):
        self.d.qvel[0] += speed * np.cos(angle)
        self.d.qvel[1] += speed * np.sin(angle)

    def step(self):
        m, d = self.m, self.d
        self.cmd += np.clip(self.want - self.cmd, -np.array(C.CMD_SLEW) * C.CONTROL_DT, np.array(C.CMD_SLEW) * C.CONTROL_DT)
        down, inv = np.zeros(3), np.zeros(4)
        mujoco.mju_negQuat(inv, d.qpos[3:7])
        mujoco.mju_rotVecQuat(down, np.array([0.0, 0.0, -1.0]), inv)
        flu = lambda v: np.array([-v[1], v[0], v[2]])                     # forward, left, up
        f = frame(flu(d.qvel[3:6]), flu(down), self.cmd, d.sensordata[self.i_angle], d.sensordata[self.i_speed], self.last, self.stand)
        self.history = np.tile(f, (HISTORY, 1)) if self.history is None else np.vstack([f, self.history[:-1]])
        self.last = self.policy(self.history.ravel())
        self.smooth += SMOOTH * (self.last - self.smooth)
        self.sent = np.vstack([self.stand + ACTION_SCALE * self.smooth, self.sent[:-1]])
        n = round(C.CONTROL_DT / C.SIM_DT)
        for k in range(n):                                               # a straight line from target to target, late by the delay
            back = 1 - (k + 1) / n + self.delay / (C.CONTROL_DT * 1000)
            i = int(np.clip(back, 0, MAX_LAG_STEPS))
            f = np.clip(back - i, 0, 1)
            d.ctrl[self.leg] = self.sent[i] * (1 - f) + self.sent[i + 1] * f
            mujoco.mj_step(m, d)
        self.time += C.CONTROL_DT
        self.fallen = self.fallen or down[2] > -np.cos(C.MAX_TILT)
        return not self.fallen


def test(a, policy):
    print(f"{a.runs} runs of 12 s each. Number: runs without a fall / average speed in cm/s\n")
    delays = (0, 20, 40, 60)
    print(f"{'':26s}" + "".join(f"{f'{x} ms late':>16s}" for x in delays))
    for name, ground, h, v, turn in (("stand", "flat", 0, 0, 0), ("walk 5 cm/s", "flat", 0, .05, 0), ("walk 10 cm/s", "flat", 0, .10, 0),
                                     ("walk 15 cm/s", "flat", 0, .15, 0), ("turn", "flat", 0, .05, .3), ("rough 10 mm", "rough", 10, .08, 0),
                                     ("rough 20 mm", "rough", 20, .08, 0), ("steps 15 mm", "steps", 15, .08, 0), ("steps 25 mm", "steps", 25, .08, 0),
                                     ("cobbles 10 mm", "cobbles", 10, .08, 0), ("cobbles 20 mm", "cobbles", 20, .08, 0),
                                     ("bumps 20 mm", "bumps", 20, .08, 0), ("bumps 30 mm", "bumps", 30, .08, 0)):
        r, row = Robot(policy, ground, h), []
        for delay in delays:
            up, way = 0, []
            for seed in range(a.runs):
                r.reset(seed)
                r.delay, r.want[:] = delay, (v, 0, turn)
                rng = np.random.default_rng(seed)
                r.push(0.05, rng.uniform(0, 2 * np.pi))
                while r.time < 12 and r.step():
                    pass
                up += not r.fallen
                way.append(np.hypot(*r.d.qpos[:2]) / r.time * 100)
            row.append(f"{up}/{a.runs}" + (f"  {np.mean(way):4.1f}" if v and not turn else ""))
        print(f"{name:26s}" + "".join(f"{x:>16s}" for x in row), flush=True)


def live(a, policy):
    import mujoco.viewer
    r = Robot(policy, a.ground, a.height)
    r.delay, r.want[0] = a.delay, a.speed
    keys = []
    with mujoco.viewer.launch_passive(r.m, r.d, key_callback=keys.append, show_left_ui=False, show_right_ui=False) as v:
        v.opt.geomgroup[3] = 0
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 1.3, -12, 40
        while v.is_running():
            t0 = time.time()
            while keys:
                k = keys.pop(0)
                if k in (265, 264):
                    r.want[0] = np.clip(r.want[0] + (0.02 if k == 265 else -0.02), -0.06, 0.22)
                elif k in (263, 262):
                    r.want[2] = np.clip(r.want[2] + (0.1 if k == 263 else -0.1), -0.4, 0.4)
                elif k == 32:
                    r.push(0.15, np.random.uniform(0, 2 * np.pi))
                elif k == 259:
                    r.reset()
                print(f"asked: {r.want[0] * 100:.0f} cm/s, turn {np.degrees(r.want[2]):.0f} deg/s", flush=True)
            if not r.step():
                print("fell, starting again")
                time.sleep(0.6)
                r.reset()
            v.cam.lookat[:] = [r.d.qpos[0], r.d.qpos[1], 0.25 if C.BIPED else 0.4]
            v.sync()
            time.sleep(max(0, C.CONTROL_DT - (time.time() - t0)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run", required=True, help="folder in learning/learning_v2/runs")
    p.add_argument("--robot", choices=("biped", "humanoid"), default=C.ROBOT)
    p.add_argument("--speed", type=float, default=0.08, help="m/s")
    p.add_argument("--delay", type=float, default=10, help="ms from the policy to the servo")
    p.add_argument("--ground", choices=("flat", "rough", "steps", "cobbles", "bumps"), default="flat")
    p.add_argument("--height", type=float, default=15, help="mm")
    p.add_argument("--test", action="store_true")
    p.add_argument("--runs", type=int, default=5)
    a = p.parse_args()
    pol = Policy(C.HERE / "runs" / a.run / "policy.npz")
    print(f"{a.run}, {pol.iterations} rounds of training")
    test(a, pol) if a.test else live(a, pol)
