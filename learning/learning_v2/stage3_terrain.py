"""Stage 3: slopes, stairs, waves and rough ground, with all the differences a real robot can have. Continues from stage 2.

    python stage3_terrain.py
"""
from mjlab.terrains.heightfield_terrains import HfPyramidSlopedTerrainCfg, HfRandomUniformTerrainCfg, HfWaveTerrainCfg
from mjlab.terrains.primitive_terrains import BoxFlatTerrainCfg, BoxInvertedPyramidStairsTerrainCfg, BoxPyramidStairsTerrainCfg

from ground import CobblestoneTerrainCfg
from ronin_task import Stage
from stage2_uneven import FINE
from trainer import train

STAIRS = dict(step_height_range=(0.0, 0.025), step_width=0.30, platform_width=1.2, border_width=0.25)

STAGE = Stage(
    name="3_terrain",
    start_from="2_uneven",
    iterations=4000,
    terrain=dict(
        flat=BoxFlatTerrainCfg(proportion=0.05),
        rough=HfRandomUniformTerrainCfg(proportion=0.15, noise_range=(0.0, 0.025), noise_step=0.0005, downsampled_scale=0.1,
                                        scale_with_difficulty=True, **FINE),
        cobbles=CobblestoneTerrainCfg(proportion=0.10, height_range=(0.0, 0.025)),
        waves=HfWaveTerrainCfg(proportion=0.10, amplitude_range=(0.0, 0.060), num_waves=4, **FINE),
        downhill=HfPyramidSlopedTerrainCfg(proportion=0.15, slope_range=(0.0, 0.14), platform_width=1.0, **FINE),       # 0.14 = 8 degrees
        uphill=HfPyramidSlopedTerrainCfg(proportion=0.15, slope_range=(0.0, 0.14), platform_width=1.0, inverted=True, **FINE),
        steps_down=BoxPyramidStairsTerrainCfg(proportion=0.15, **STAIRS),
        steps_up=BoxInvertedPyramidStairsTerrainCfg(proportion=0.15, **STAIRS),
    ),
    delay_ms=(0, 60),
    push=0.18,
    friction=(0.45, 1.1),
    strength=(0.80, 1.0),
    stiffness=(0.7, 1.3),
    extra_mass=(-0.10, 0.35),
    joint_zero=0.0175,             # one degree
    speed_forward=(-0.05, 0.20),
)

if __name__ == "__main__":
    train(STAGE)
