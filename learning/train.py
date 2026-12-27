"""Train Ronin to walk with PPO (Stable-Baselines3). Runs on the CPU, no graphics card needed.

    python train.py --name walk1                     # normal run, 30 million steps
    python train.py --name quick --steps 2e6         # short try-out
    python train.py --name walk2 --resume walk1      # continue from an earlier run
    python train.py --name fine --resume-pretrained  # fine-tune the policy that comes with the repo
    python train.py --name twoknee --two-knee        # same training with two servos on each knee

Every run is saved in runs/<name>/: policy.npz (for play.py and evaluate.py), model.zip (to continue),
progress.csv, and TensorBoard logs. Ctrl+C stops early and still saves.
"""
import argparse
import csv
import json
import os
import time

import numpy as np
import torch as th
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback

import config as C
from policy import export, torch_policy_class
from ronin_env import RoninVecEnv


class Progress(BaseCallback):
    def __init__(self, folder, two_knee, every):
        super().__init__()
        self.folder, self.two_knee, self.every, self.next = folder, two_knee, every, 0
        self.t0, self.done, self.falls = time.time(), 0, 0
        self.file, self.start_level, self.saves = None, 0.3, 0

    def _on_step(self):
        for i in self.locals["infos"]:
            if "episode" in i:
                self.done += 1
                self.falls += not i["TimeLimit.truncated"]
        return True

    def _on_rollout_end(self):
        env, n = self.training_env, self.num_timesteps
        # the ground gets rougher over the first 40 % of the run
        done = 1 - self.model._current_progress_remaining
        env.level = min(1.0, self.start_level + (1 - self.start_level) * done / 0.4)
        fall = 100 * self.falls / max(self.done, 1)
        for k, v in env.ep_terms.items():
            self.logger.record("style/" + k, float(v))
        for k, v in env.stats.items():
            self.logger.record("walk/" + k, v)
        self.logger.record("walk/falls_percent", fall)
        if n >= self.next:
            self.next = n + self.every
            row = dict(steps=n, minutes=round((time.time() - self.t0) / 60, 1), falls_percent=round(fall, 1),
                       **{k: round(v, 3) for k, v in env.stats.items()},
                       **{k: round(float(v), 3) for k, v in env.ep_terms.items()})
            if self.file is None:
                self.file = open(os.path.join(self.folder, "progress.csv"), "a", newline="")
                self.csv = csv.DictWriter(self.file, row.keys())
                if self.file.tell() == 0:
                    self.csv.writeheader()
            self.csv.writerow(row)
            self.file.flush()
            print(f"{n/1e6:6.2f} M steps | {row['minutes']:6.1f} min | falls {fall:4.1f} % | "
                  f"speed error {env.stats['speed_error_cm_s']:.1f} cm/s | natural joints {row['natural_joints']:.2f} | "
                  f"upright {row['upright']:.2f} | knee load {env.stats['knee_load']:.2f}", flush=True)
            export(self.model, os.path.join(self.folder, "policy.npz"), self.two_knee)
            self.model.save(os.path.join(self.folder, "model.zip"))
            if self.saves % 10 == 0:          # keep some older ones too: the last policy is not always the best
                self.model.save(os.path.join(self.folder, f"model_{n/1e6:.1f}M.zip"))
                export(self.model, os.path.join(self.folder, f"policy_{n/1e6:.1f}M.npz"), self.two_knee)
            self.saves += 1
            self.done = self.falls = 0


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--name", required=True)
    p.add_argument("--stage", choices=("walk", "rough", "obstacles"), default="walk", help="rough: rougher ground and cobblestones. obstacles: feet lifted higher, road bumps and platforms")
    p.add_argument("--robot", choices=("humanoid", "biped"), default="humanoid", help="biped: legs and pelvis only")
    p.add_argument("--version", choices=("v0.12.3", "v0.12.2", "v0.12.1", "v0.12", "v0.11"), default="v0.12.3", help="robot version")
    p.add_argument("--steps", type=float, default=30e6)
    p.add_argument("--envs", type=int, default=256, help="robots trained at once")
    p.add_argument("--threads", type=int, default=os.cpu_count())
    p.add_argument("--resume", help="name of an earlier run to continue from")
    p.add_argument("--resume-pretrained", action="store_true", help="start from the policy that comes with the repo")
    p.add_argument("--two-knee", action="store_true")
    p.add_argument("--level", type=float, default=0.3, help="how rough the ground is at the start, 0 to 1")
    p.add_argument("--lr", type=float, help="learning rate at the start (default 5e-4, or 2e-4 when continuing)")
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()
    folder = os.path.join(C.HERE, "runs", a.name)
    os.makedirs(folder, exist_ok=True)
    json.dump({k: getattr(C, k) for k in ("REWARD", "RANDOM", "PPO", "SERVOS", "VX", "VY", "YAW")},
              open(os.path.join(folder, "settings.json"), "w"), indent=1)
    th.set_num_threads(a.threads)
    env = RoninVecEnv(a.envs, a.threads, a.two_knee, a.seed)
    lr0, lr1 = C.LEARNING_RATE
    if a.lr or a.resume or a.resume_pretrained:
        lr0 = a.lr or 2e-4
        lr1 = min(lr1, lr0 / 4)
    rate = lambda left: lr1 + (lr0 - lr1) * left
    try:
        import tensorboard  # noqa: F401
        tb = folder
    except ImportError:
        tb = None
    if a.resume or a.resume_pretrained:
        old = (str(C.PRETRAINED).replace(".npz", "_model.zip") if a.resume_pretrained
               else os.path.join(C.HERE, "runs", a.resume, "model.zip"))
        model = PPO.load(old, env=env, device="cpu",
                         custom_objects=dict(learning_rate=rate, policy_class=torch_policy_class()),
                         tensorboard_log=tb, **C.PPO)
    else:
        model = PPO(torch_policy_class(), env, learning_rate=rate, device="cpu", seed=a.seed, verbose=0,
                    tensorboard_log=tb, policy_kwargs=dict(log_std_init=C.LOG_STD, ortho_init=True), **C.PPO)
    with th.no_grad():
        model.policy.log_std.fill_(C.LOG_STD)
    model.policy.log_std.requires_grad_(False)          # constant exploration, see config.LOG_STD
    cb = Progress(folder, a.two_knee, max(a.steps / 100, a.envs * C.PPO["n_steps"]))
    cb.start_level = a.level
    print(f"Training '{a.name}': {a.steps/1e6:.0f} M steps, {a.envs} robots, {a.threads} threads, "
          f"{'two servos' if a.two_knee else 'one servo'} per knee")
    try:
        model.learn(int(a.steps), callback=cb, reset_num_timesteps=not (a.resume or a.resume_pretrained))
    except KeyboardInterrupt:
        print("Stopped early, saving.")
    export(model, os.path.join(folder, "policy.npz"), a.two_knee)
    model.save(os.path.join(folder, "model.zip"))
    env.close()
    print("Saved in", folder)
    print(f"Next:  python evaluate.py --run {a.name}     python play.py --run {a.name}")


if __name__ == "__main__":
    main()
