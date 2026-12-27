"""Uploads the history of a finished CPU pretraining to Weights & Biases. Needs: pip install wandb, and the key: once `wandb login`, or in the file .env (see secret.py)

    python upload_wandb.py                                  # the CPU pretraining: pretrained/rewards_alone.csv
    python upload_wandb.py --file pretrained/from_zero.csv
"""
import argparse
import csv
from pathlib import Path

import wandb

from secret import wandb_key

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument("--file", type=Path, default=Path(__file__).resolve().parent / "pretrained" / "rewards_alone.csv")
p.add_argument("--project", default="ronin")
p.add_argument("--name")
a = p.parse_args()
wandb_key()
OVERVIEW = ("steps_M", "minutes", "steps_per_s", "seconds_upright", "speed_cm_s", "asked_cm_s", "lift_mm")
with wandb.init(project=a.project, name=a.name or f"{a.file.stem}_cpu_pretraining", config=dict(file=a.file.name)) as run:
    for row in csv.DictReader(open(a.file, newline="")):
        x = {k: float(v) for k, v in row.items()}
        run.log({**{f"walk/{k}": x[k] for k in OVERVIEW if k in x}, **{f"reward/{k}": v for k, v in x.items() if k not in OVERVIEW + ("round",)}},
                step=int(x["round"]))
