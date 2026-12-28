"""Trains one stage and saves policy.npz. Called by the stage scripts."""
import argparse
import sys
from dataclasses import asdict

import numpy as np
import torch

from ronin_task import C, Stage, make_env_cfg

from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg, RslRlVecEnvWrapper
from mjlab.utils.torch import configure_torch_backends

RUNS, PRETRAINED = C.HERE / "runs", C.HERE / "pretrained"
STD = 0.05               # how much the policy varies its output to try something new, in units of 0.25 rad
STD_SCRATCH = 0.15       # without an earlier policy it has to try more
STD_HIP_ROLL = 0.02      # the same for the hip roll. It is so stiff that 0.3 degrees already take it to its full torque
KL = 0.02                # how much the policy may change per round. PPO sets the actor's learning rate by it
ACTOR_RATE = 5e-4        # highest learning rate of the actor (the walking policy)
CRITIC_RATE = 5e-4       # learning rate of the critic. Its own, because the careful steps of the actor are far too small for it
WARMUP = 30              # rounds in which only the critic learns, before a policy from another training goes on learning


def ppo(name, iterations):
    """PPO, the usual learning method for walking robots: try small changes, keep what earned more reward."""
    return RslRlOnPolicyRunnerCfg(
        actor=RslRlModelCfg(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True, distribution_cfg={
            "class_name": "GaussianDistribution", "init_std": STD, "std_type": "log"}),
        critic=RslRlModelCfg(hidden_dims=(512, 256, 128), activation="elu", obs_normalization=True),
        algorithm=RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2, entropy_coef=0.001, num_learning_epochs=5,
            num_mini_batches=4, learning_rate=1e-3, schedule="adaptive", gamma=0.99, lam=0.95, desired_kl=KL, max_grad_norm=1.0),
        experiment_name="ronin", run_name=name, logger="tensorboard", upload_model=False, save_interval=100,
        num_steps_per_env=24, max_iterations=iterations)


def set_std(actor):
    std = torch.full((12,), STD)
    std[[1, 7]] = STD_HIP_ROLL
    with torch.no_grad():
        actor.distribution.log_std_param.copy_(std.log())


class Runner(MjlabOnPolicyRunner):
    """Also writes policy.npz at every save. watch.py needs only that file."""
    folder = None

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        opt, critic = self.alg.optimizer, list(self.alg.critic.parameters())
        ids = {id(p) for p in critic}
        first = opt.param_groups[0]
        first["params"] = [p for p in first["params"] if id(p) not in ids]
        opt.add_param_group({"params": critic})

        def rates(o, *_):
            self.alg.learning_rate = min(self.alg.learning_rate, ACTOR_RATE)
            o.param_groups[0]["lr"], o.param_groups[1]["lr"] = self.alg.learning_rate, CRITIC_RATE
        opt.register_step_pre_hook(rates)
        set_std(self.alg.actor)

    def start_from(self, path):
        """Takes over a trained policy: networks yes, optimizer no, fresh curiosity. Then the critic learns alone for a while."""
        self.load(str(path), load_cfg={"actor": True, "critic": True, "optimizer": False, "iteration": False, "rnd": False})
        set_std(self.alg.actor)
        self.warm_up()

    def warm_up(self):
        moving = [p for p in self.alg.actor.parameters() if p.requires_grad]
        for p in moving:
            p.requires_grad_(False)
        self.learn(WARMUP)
        for p in moving:
            p.requires_grad_(True)
        self.alg.learning_rate = 5e-5

    def save(self, path, infos=None):
        super().save(path, infos)
        p = self.alg.get_policy()
        layers = [x for x in p.modules() if isinstance(x, torch.nn.Linear)]
        norm = next(x for x in p.modules() if type(x).__name__ == "EmpiricalNormalization")
        out = dict(layers=len(layers), iterations=self.current_learning_iteration + 1,
                   mean=norm.mean.cpu().numpy(), std=norm.std.cpu().numpy())
        for i, x in enumerate(layers):
            out[f"w{i}"], out[f"b{i}"] = x.weight.detach().cpu().numpy(), x.bias.detach().cpu().numpy()
        np.savez(self.folder / "policy.npz", **out)


def newest(run):
    files = sorted((RUNS / run).glob("model_*.pt"), key=lambda f: int(f.stem.split("_")[1]))
    if not files:
        raise SystemExit(f"No trained policy in {RUNS / run}. Run the stage before this one first, or use --from NAME or --scratch.")
    return files[-1]


def train(stage: Stage):
    p = argparse.ArgumentParser(description=sys.modules["__main__"].__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--name", default=f"{C.ROBOT}_{stage.name}", help="folder in learning/learning_v2/runs")
    p.add_argument("--from", dest="start", default=stage.start_from and f"{C.ROBOT}_{stage.start_from}", help="run to continue from")
    p.add_argument("--pretrained", action="store_true", help="start from pretrained/<robot>_<stage>.pt, which comes with the repo")
    p.add_argument("--scratch", action="store_true", help="start with an untrained policy")
    p.add_argument("--robot", choices=("biped", "humanoid"), default=C.ROBOT)
    p.add_argument("--envs", type=int, default=4096, help="robots at once. 2048 if the GPU runs out of memory")
    p.add_argument("--iterations", type=int, default=stage.iterations)
    p.add_argument("--delay", type=float, nargs=2, metavar=("MIN", "MAX"), help="ms, instead of the stage's own range")
    p.add_argument("--wandb", action="store_true", help="show the progress live in Weights & Biases, project ronin. Key: from `wandb login` or the file .env")
    p.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu")
    p.add_argument("--seed", type=int, default=0)
    a = p.parse_args()
    if a.device == "cpu":
        print("No NVIDIA GPU found. On the CPU this is only good for a quick check with --envs 16 --iterations 2.")
    if a.delay:
        stage.delay_ms = tuple(a.delay)
    assert stage.delay_ms[1] + stage.jitter_ms <= 100, "at most 100 ms, see MAX_LAG_STEPS in robot_io.py"
    if a.pretrained:
        start = PRETRAINED / f"{C.ROBOT}_{stage.name}.pt"
        if not start.exists():
            raise SystemExit(f"{start.name} does not exist yet. Make it with pretrain_cpu.py, or leave out --pretrained.")
    else:
        start = None if a.scratch or not a.start else newest(a.start)
    configure_torch_backends()
    folder = RUNS / a.name
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "stage.txt").write_text(repr(stage), encoding="utf-8")
    cfg = make_env_cfg(stage, a.envs)
    cfg.seed = a.seed
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg=cfg, device=a.device))
    rl = ppo(a.name, a.iterations)
    rl.seed = a.seed
    if a.wandb:
        from secret import wandb_key
        wandb_key()
        rl.logger, rl.wandb_project = "wandb", "ronin"
    Runner.folder = folder
    runner = Runner(env, asdict(rl), str(folder), a.device)
    if a.scratch:
        with torch.no_grad():
            runner.alg.actor.distribution.log_std_param.fill_(float(np.log(STD_SCRATCH)))
    if start:
        runner.start_from(start)
        print("Continuing from", start)
    runner.learn(num_learning_iterations=a.iterations, init_at_random_ep_len=not start)
    env.close()
    print(f"\nSaved in {folder}\nWatch it on any PC:  python watch.py --run {a.name}\nTest it:             python watch.py --run {a.name} --test")
