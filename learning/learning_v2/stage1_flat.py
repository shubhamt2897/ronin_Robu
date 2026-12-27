"""Stage 1: learn to walk on a flat floor, from nothing.

    python stage1_flat.py                  # legs only (biped)
    python stage1_flat.py --robot humanoid
"""
from ronin_task import Stage
from trainer import train

STAGE = Stage(
    name="1_flat",
    iterations=3000,
    delay_ms=(0, 20),              # commands arrive a little late from the first day
    speed_forward=(-0.05, 0.15),
    foot_lift=0.030,               # m, wanted height of the swinging foot. Raised in every stage
)

if __name__ == "__main__":
    train(STAGE)
