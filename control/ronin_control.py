"""One control program for every Ronin: desk companion, desk bimanual, biped and humanoid.

Runs on the Jetson, in the chest or on the desk by USB cable. It looks which modules answer, picks the matching robot
and runs the 50 Hz loop. A laptop in the network only sends wishes: walking velocity and joint targets. If it goes
silent, the robot stops.

    python ronin_control.py sim --robot humanoid        # try it in MuJoCo with a picture
    python ronin_control.py send --forward 8            # second terminal: walk with 8 cm/s until Ctrl+C
    python ronin_control.py send --joint right_elbow_flex=20
    python ronin_control.py scan --right-arm COM5 --left-arm COM6 --legs COM7   # real robot: only reads
    python ronin_control.py test                        # automatic check without a picture

From another computer: set the same RONIN_KEY on both, then  sim --listen 0.0.0.0  and  send --to 192.168.1.20
"""
import argparse
import hashlib
import hmac
import json
import os
import socket
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
VERSION, PORT = "v0.12.3", 5005
DT = 0.02            # s, control loop
SILENT = 0.3         # s without a message: stop walking and hold the joints
MAX_SPEED = (0.12, 0.04, 0.30)     # m/s forward, m/s sideways, rad/s turning
JOINT_SPEED = 1.0    # rad/s, a remote target is never followed faster
LOW_VOLTS, HOT = 10.5, 65          # warnings of the scan

ARM = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "grip")
LEG = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_A", "ankle_B")
# module: servo number -> joint. Every arm has its own USB board and the IDs 1 to 6, as LeRobot expects. So the
# right arm's numbers 11 to 16 exist only in this program. Left and right are the robot's own sides. The neck hangs on the ESP32, not on a servo board.
MODULES = {
    "left_arm": {1 + i: "left_" + j for i, j in enumerate(ARM)},
    "right_arm": {11 + i: "right_" + j for i, j in enumerate(ARM)},
    "left_leg": {21 + i: "left_" + j for i, j in enumerate(LEG)},
    "right_leg": {31 + i: "right_" + j for i, j in enumerate(LEG)},
    "neck": {41: "neck_yaw", 42: "neck_tilt"},
}
ROBOTS = {
    "desk_companion": {"neck"},
    "desk_bimanual": {"neck", "right_arm", "left_arm"},
    "biped": {"right_leg", "left_leg"},
    "humanoid": set(MODULES),
}


def which_robot(ids):
    """Robot that fits the servo IDs that answered. Stops with a clear message if something is missing."""
    ids, found = set(ids), set()
    for name, servos in MODULES.items():
        here = ids & set(servos)
        if here and len(here) < len(servos):
            gone = [f"{servos[i]} (ID {i})" for i in sorted(set(servos) - here)]
            raise SystemExit(f"{name}: no answer from {', '.join(gone)}. Check plug and power, nothing was started.")
        if here:
            found.add(name)
    for robot, need in ROBOTS.items():
        if found == need:
            return robot
    raise SystemExit(f"These modules don't make a known robot: {', '.join(sorted(found)) or 'none'}")


# ------------------------------------------------------------ messages from the remote computer
def key():
    return os.environ.get("RONIN_KEY", "").encode()


def pack(msg):
    body = json.dumps(msg)
    return json.dumps(dict(body=body, sign=hmac.new(key(), body.encode(), hashlib.sha256).hexdigest())).encode()


class Remote:
    """Newest wish over UDP. Old, unsigned or broken messages are dropped."""
    def __init__(self, listen="127.0.0.1", port=PORT):
        if listen != "127.0.0.1" and not key():
            raise SystemExit("Set RONIN_KEY on both computers before you open the control to the network.")
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind((listen, port))
        self.s.setblocking(False)
        self.last, self.nr, self.v, self.joints = -1e9, 0, np.zeros(3), {}

    def update(self, now):
        while True:
            try:
                raw = self.s.recv(4096)
            except BlockingIOError:
                break
            except OSError:          # Windows reports a closed sender this way
                continue
            try:
                m = json.loads(raw)
                if not hmac.compare_digest(m["sign"], hmac.new(key(), m["body"].encode(), hashlib.sha256).hexdigest()):
                    continue
                m = json.loads(m["body"])
                v = np.array(m.get("v", [0, 0, 0]), float)
                joints = {str(k): float(x) for k, x in m.get("joints", {}).items()}
                if m["nr"] <= self.nr or v.shape != (3,) or not np.isfinite([*v, *joints.values()]).all():
                    continue
            except (ValueError, KeyError, TypeError, AttributeError):
                continue
            self.nr, self.last, self.joints = m["nr"], now, joints
            self.v = np.clip(v, -np.array(MAX_SPEED), MAX_SPEED)
        self.alive = now - self.last < SILENT
        if not self.alive:
            self.v, self.joints = np.zeros(3), {}
        return self.v, self.joints


def send(to, v=(0, 0, 0), joints=None, sock=socket.socket(socket.AF_INET, socket.SOCK_DGRAM)):
    sock.sendto(pack(dict(nr=time.time_ns(), v=list(v), joints=joints or {})), (to, PORT))


# ------------------------------------------------------------ robots
class SimRobot:
    """The chosen robot in MuJoCo. Legs always use the walking policy on board, never the remote computer."""
    def __init__(self, robot):
        import mujoco
        self.mj, self.robot, self.walker = mujoco, robot, None
        if "right_leg" in ROBOTS[robot]:
            os.environ.update(RONIN_ROBOT=robot, RONIN_VERSION=VERSION)
            sys.path.insert(0, str(HERE.parent / "learning"))
            from policy import find_policy
            from sim import Walker
            self.walker = Walker(find_policy()[0])
            self.m, self.d = self.walker.m, self.walker.d
        else:
            f = HERE.parent / "ronin_stacks" / VERSION
            f = f / (f"ronin_{robot}_{VERSION}_jaw_scene.xml" if robot == "desk_bimanual" else f"ronin_{robot}_{VERSION}_scene.xml")
            self.m = mujoco.MjModel.from_xml_path(str(f))
            self.d = mujoco.MjData(self.m)
            mujoco.mj_resetDataKeyframe(self.m, self.d, 0)
            mujoco.mj_forward(self.m, self.d)
        legs = [j for k in ("right_leg", "left_leg") for j in MODULES[k].values()]
        self.free = {n: i for i in range(self.m.nu) if (n := self.m.actuator(i).name) not in legs}
        self.goal = {}

    def ids(self):
        names = {self.m.actuator(i).name for i in range(self.m.nu)}
        return [i for s in MODULES.values() for i, j in s.items() if j in names]

    def step(self, v, joints):
        m, d = self.m, self.d
        for n, want in joints.items():
            if n in self.free:                  # leg joints and unknown names are ignored
                self.goal[n] = float(np.clip(want, *m.jnt_range[m.actuator_trnid[self.free[n], 0]]))
        if not joints:                          # nobody asks for anything: hold where the joints are now
            self.goal = {n: d.ctrl[self.free[n]] for n in self.goal}
        for n, g in self.goal.items():
            i = self.free[n]
            d.ctrl[i] += np.clip(g - d.ctrl[i], -JOINT_SPEED * DT, JOINT_SPEED * DT)
        if self.walker:
            w = self.walker
            w.arm = np.array([a for a in w.arm if m.actuator(a).name not in self.goal], int)   # arm swing makes way
            w.command(*v)
            return w.step()
        for _ in range(round(DT / m.opt.timestep)):
            self.mj.mj_step(m, d)
        return True


class Bus:
    """Reads one Feetech bus (STS servos). Written from the data sheet, not yet tried on a real servo."""
    def __init__(self, port):
        import scservo_sdk as scs               # pip install feetech-servo-sdk
        self.port, self.p = scs.PortHandler(port), scs.PacketHandler(0)
        if not self.port.openPort() or not self.port.setBaudRate(1_000_000):
            raise SystemExit(f"Can't open {port}")

    def look(self, ids):
        out = {}
        for i in ids:
            if self.p.ping(self.port, i)[1] == 0:
                volts, temp = self.p.read1ByteTxRx(self.port, i, 62)[0] / 10, self.p.read1ByteTxRx(self.port, i, 63)[0]
                out[i] = (volts, temp)
        return out


# ------------------------------------------------------------ commands
def run(robot, remote, seconds=None, picture=True, clock=time.monotonic, each=None):
    robot_name = which_robot(robot.ids())
    print(f"Found: {robot_name}. Waiting for wishes on UDP port {PORT}.")
    view = None
    if picture:
        import mujoco.viewer
        view = mujoco.viewer.launch_passive(robot.m, robot.d)
    was, t0 = None, clock()
    while (not view or view.is_running()) and (seconds is None or clock() - t0 < seconds):
        t = time.monotonic()
        v, joints = remote.update(clock())
        if remote.alive != was:
            print("Remote computer connected" if remote.alive else "No remote computer: standing still, joints hold")
            was = remote.alive
        if not robot.step(v, joints):
            print("Fell over, stopped")
            return False
        if each:
            each()
        if view:
            view.sync()
            time.sleep(max(0, DT - (time.monotonic() - t)))
    return True


def test():
    """Every robot is recognised, missing servos are named, silence stops the robot, bad messages are ignored."""
    import subprocess
    if "--one" not in sys.argv:
        for ids, ok in (([41, 42], "desk_companion"), ([*range(21, 27), *range(31, 37)], "biped")):
            assert which_robot(ids) == ok
        for bad in ([41], [*range(1, 7), 41, 42], []):
            try:
                which_robot(bad)
            except SystemExit as e:
                print("refused as planned:", e)
            else:
                raise AssertionError(bad)
        for r in ROBOTS:
            subprocess.run([sys.executable, __file__, "test", "--one", r], check=True)
        return print("All control tests passed")
    name = sys.argv[-1]
    bot, rem, t, log = SimRobot(name), Remote(port=0), [0.0], []
    port = rem.s.getsockname()[1]
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    arm = "right_elbow_flex" if "right_arm" in ROBOTS[name] else "neck_yaw" if "neck" in ROBOTS[name] else "right_knee"
    start = bot.d.ctrl[bot.m.actuator(arm).id]

    def tick():
        t[0] += DT
        if t[0] < 6:                             # 6 s of wishes, then silence
            out.sendto(pack(dict(nr=round(t[0] * 1000), v=[0.08, 0, 0], joints={arm: start + 0.5, "nonsense": 1})), ("127.0.0.1", port))
        out.sendto(b"rubbish", ("127.0.0.1", port))
        out.sendto(json.dumps(dict(body='{"nr": 1e15, "v": [9, 9, 9]}', sign="00")).encode(), ("127.0.0.1", port))
        log.append((t[0], bot.d.ctrl[bot.m.actuator(arm).id], *(bot.walker.vel_avg if bot.walker else (0, 0, 0))))
    assert run(bot, rem, 12, False, lambda: t[0], tick), "fell"
    x = np.array(log)
    moved = x[int(5.5 / DT), 1] - start
    if arm != "right_knee":
        assert abs(moved - 0.5) < 0.02 and np.ptp(x[int(7 / DT):, 1]) < 1e-6, moved
    if bot.walker:
        assert x[int(5.5 / DT), 2] > 0.05 and abs(x[-50:, 2]).max() < 0.015, (x[int(5.5 / DT), 2], abs(x[-50:, 2]).max())
    print(f"{name}: ok, walked {100 * x[int(5.5 / DT), 2]:.0f} cm/s, after silence {100 * abs(x[-50:, 2]).max():.1f} cm/s")


def main():
    if sys.argv[1:2] == ["test"]:
        return test()
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    s = p.add_subparsers(dest="do", required=True)
    a = s.add_parser("sim"); a.add_argument("--robot", choices=ROBOTS, default="humanoid"); a.add_argument("--listen", default="127.0.0.1")
    a = s.add_parser("send"); a.add_argument("--to", default="127.0.0.1")
    a.add_argument("--forward", type=float, default=0, help="cm/s"); a.add_argument("--left", type=float, default=0, help="cm/s")
    a.add_argument("--turn", type=float, default=0, help="degrees/s to the left")
    a.add_argument("--joint", action="append", default=[], help="name=degrees")
    a = s.add_parser("scan"); [a.add_argument("--" + n, help="port") for n in ("right-arm", "left-arm", "legs", "neck")]
    s.add_parser("test")
    a = p.parse_args()
    if a.do == "sim":
        run(SimRobot(a.robot), Remote(a.listen))
    elif a.do == "send":
        joints = {k: np.radians(float(x)) for k, x in (j.split("=") for j in a.joint)}
        print("Sending, Ctrl+C stops the robot")
        try:
            while True:
                send(a.to, (a.forward / 100, a.left / 100, np.radians(a.turn)), joints)
                time.sleep(DT)
        except KeyboardInterrupt:
            pass
    else:
        seen = {}
        for port, mods, off in ((a.right_arm, ("right_arm",), 10), (a.left_arm, ("left_arm",), 0),
                                (a.legs, ("right_leg", "left_leg"), 0), (a.neck, ("neck",), 0)):
            if port:
                found = Bus(port).look([i - off for k in mods for i in MODULES[k]])
                seen.update({i + off: x for i, x in found.items()})
        names = {i: j for s in MODULES.values() for i, j in s.items()}
        for i, (volts, temp) in sorted(seen.items()):
            low = LOW_VOLTS if i < 41 else 5.0      # the neck runs on 6 V
            print(f"{i:3d} {names[i]:22s} {volts:4.1f} V {temp:3d} C{'  LOW VOLTAGE' if volts < low else ''}{'  HOT' if temp > HOT else ''}")
        print("Robot:", which_robot(seen))


if __name__ == "__main__":
    main()
