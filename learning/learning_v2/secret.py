"""Reads WANDB_API_KEY from the untracked file .env in the main folder. Not needed after `wandb login`.

.env has one line:  WANDB_API_KEY=...
"""
import os
from pathlib import Path


def wandb_key():
    """Hands the key to wandb through the environment of this program only. It is never printed or logged."""
    file = Path(__file__).resolve().parents[2] / ".env"
    if "WANDB_API_KEY" in os.environ or not file.exists():
        return
    for line in file.read_text(encoding="utf-8-sig").splitlines():
        name, _, value = line.strip().partition("=")
        if name.strip() == "WANDB_API_KEY" and value.strip():
            os.environ["WANDB_API_KEY"] = value.strip().strip("\"'")
