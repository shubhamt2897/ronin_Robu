"""Stage 2: uneven ground, later commands and light pushes. Continues from stage 1.

    python stage2_uneven.py
"""
from mjlab.terrains.heightfield_terrains import HfRandomUniformTerrainCfg, HfWaveTerrainCfg
from mjlab.terrains.primitive_terrains import BoxFlatTerrainCfg

from ground import CobblestoneTerrainCfg
from ronin_task import Stage
from trainer import train

FINE = dict(horizontal_scale=0.05, vertical_scale=0.0005, border_width=0.25)      # m, fine enough for a 15 cm foot

STAGE = Stage(
    name="2_uneven",
    start_from="1_flat",
    iterations=3000,
    terrain=dict(                  # share of robots, and the ground from the easiest to the hardest level
        flat=BoxFlatTerrainCfg(proportion=0.2),
        rough=HfRandomUniformTerrainCfg(proportion=0.35, noise_range=(0.0, 0.020), noise_step=0.0005, downsampled_scale=0.1,
                                        scale_with_difficulty=True, **FINE),
        cobbles=CobblestoneTerrainCfg(proportion=0.25, height_range=(0.0, 0.020)),
        waves=HfWaveTerrainCfg(proportion=0.2, amplitude_range=(0.0, 0.050), num_waves=4, **FINE),
    ),
    delay_ms=(0, 40),
    push=0.10,
    friction=(0.5, 1.1),
    joint_zero=0.009,              # half a degree
    speed_forward=(-0.05, 0.18),
)

if __name__ == "__main__":
    train(STAGE)
