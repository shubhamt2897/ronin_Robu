"""The three ways of walking that play.py and evaluate.py can show.

corrected   learning/       planned walk, corrected 50 times per second by a trained policy (default)
planned     learning/       the planned walk alone, without a policy
rewards     learning_v2/    no plan and no step clock, everything learned from rewards
"""
import importlib.util
import sys

import config as C
from policy import NoPolicy, find_policy

METHODS = {"corrected": "Planned walk + RL corrections", "planned": "Planned walk only", "rewards": "Learned from rewards (v2)"}
V2 = C.HERE / "learning_v2"


def _v2_module():
    """learning_v2/robot_io.py. It has its own config.py, which must not replace the one used here."""
    def load(name, file):
        spec = importlib.util.spec_from_file_location(name, V2 / file)
        m = importlib.util.module_from_spec(spec)
        sys.modules[name] = m
        spec.loader.exec_module(m)
        return m
    mine = sys.modules["config"]
    try:
        load("config", "config.py")
        return load("robot_io", "robot_io.py")
    finally:
        sys.modules["config"] = mine


class RewardsPolicy:
    """A policy of learning_v2, with what goes in and out of it."""
    two_knee = False

    def __init__(self, path):
        self.io = _v2_module()
        self.net = self.io.Policy(path)
        self.rounds, self.path = self.net.iterations, path


def find_rewards_policy(run=None):
    """The policy of a run in learning_v2/runs, or the furthest stage in learning_v2/pretrained. None if there is none yet."""
    if run:
        path = V2 / "runs" / run / "policy.npz"
        if not path.exists():
            path = V2 / "pretrained" / "versions" / f"{run}.npz"      # earlier versions, see VERSIONS.md
        if not path.exists():
            raise SystemExit(f"No policy in {V2 / 'runs' / run} and none called {run} in {path.parent}")
        return RewardsPolicy(path)
    if C.VERSION != "v0.12.3":
        return None
    files = sorted((V2 / "pretrained").glob(f"{C.ROBOT}_*.npz"))
    return RewardsPolicy(files[-1]) if files else None


def load(method, run=None):
    """Old policy, new policy and what was loaded, as text. --run belongs to the chosen method."""
    old, path = find_policy(run if method != "rewards" else None)
    new = find_rewards_policy(run if method == "rewards" else None)
    if method == "rewards" and new is None:
        raise SystemExit(f"No {C.ROBOT} policy from learning_v2 for {C.VERSION} yet. Try --robot biped, or train one there first.")
    text = {"corrected": f"{path}  ({old.steps / 1e6:.1f} million steps)", "planned": "none",
            "rewards": f"{new.path}  ({new.rounds} rounds)" if new else ""}[method]
    return NoPolicy() if method == "planned" else old, new, text


def arguments(p):
    """Command line options shared by play.py and evaluate.py."""
    p.add_argument("--method", choices=METHODS, default="corrected", help="; ".join(f"{k}: {v}" for k, v in METHODS.items()))
    p.add_argument("--delay", type=float, default=10, metavar="MS", help="time from the policy to the servo in ms, 0 to 100. Training: 0 to 20")
