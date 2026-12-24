"""The walking policy. The actor sees only what the real robot can measure. The critic, used only in training,
also sees true speed, foot loads and friction."""
import numpy as np

import config as C
from gait import ACTOR_OBS


class NumpyPolicy:
    """Runs a trained policy with numpy only: quick, no PyTorch, fine for a Raspberry Pi."""
    def __init__(self, path):
        z = np.load(path)
        self.two_knee = bool(z["two_knee"])
        self.steps = int(z["steps"])
        self.W = [z[f"w{i}"] for i in range(int(z["layers"]))]
        self.b = [z[f"b{i}"] for i in range(int(z["layers"]))]

    def __call__(self, obs):
        x = np.asarray(obs, np.float64)[..., :ACTOR_OBS]
        for i, (W, b) in enumerate(zip(self.W, self.b)):
            x = x @ W.T + b
            if i < len(self.W) - 1:
                x = np.where(x > 0, x, np.expm1(np.minimum(x, 0)))     # ELU
        return np.clip(x, -C.ACTION_CLIP, C.ACTION_CLIP)


class NoPolicy:
    """The planned gait without any corrections, for comparison."""
    two_knee, steps = False, 0

    def __call__(self, obs):
        return np.zeros((len(obs), 12))


def find_policy(run=None):
    """The policy of a run, or the one that comes with the repo. Without any, the planned gait alone."""
    path = C.HERE / "runs" / run / "policy.npz" if run else C.HERE / "pretrained" / "ronin_v0.11_walk.npz"
    if path.exists():
        return NumpyPolicy(path), path
    if run:
        raise SystemExit(f"No policy in {path}. Train one first:  python train.py --name {run}")
    print("No trained policy found, so this shows the planned gait without RL.")
    return NoPolicy(), "planned gait"


def torch_policy_class():
    """Built on demand, so the test tools do not need PyTorch."""
    import torch as th
    from stable_baselines3.common.policies import ActorCriticPolicy
    from torch import nn

    def mlp(sizes):
        out = []
        for a, b in zip(sizes, sizes[1:]):
            out += [nn.Linear(a, b), nn.ELU()]
        return nn.Sequential(*out)

    class Split(nn.Module):
        def __init__(self, n):
            super().__init__()
            self.pi, self.vf = mlp([ACTOR_OBS] + C.NET["pi"]), mlp([n] + C.NET["vf"])
            self.latent_dim_pi, self.latent_dim_vf = C.NET["pi"][-1], C.NET["vf"][-1]

        def forward(self, x):
            return self.forward_actor(x), self.forward_critic(x)

        def forward_actor(self, x):
            return self.pi(x[:, :ACTOR_OBS])

        def forward_critic(self, x):
            return self.vf(x)

    class RoninPolicy(ActorCriticPolicy):
        def _build_mlp_extractor(self):
            self.mlp_extractor = Split(self.features_dim)

    return RoninPolicy


def export(model, path, two_knee):
    """Saves the actor as plain arrays (.npz) for play.py, evaluate.py and the robot."""
    from torch import nn
    p = model.policy
    layers = [x for x in p.mlp_extractor.pi if isinstance(x, nn.Linear)] + [p.action_net]
    out = dict(layers=len(layers), two_knee=two_knee, steps=model.num_timesteps)
    for i, x in enumerate(layers):
        out[f"w{i}"], out[f"b{i}"] = x.weight.detach().cpu().numpy(), x.bias.detach().cpu().numpy()
    np.savez(path, **out)
