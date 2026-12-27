"""Stage 4: road bumps, blocks and higher steps. Continues from stage 3.

The robot does not see the ground. It feels an obstacle with the foot and reacts. The hardest level, 40 mm, may stay out of reach.
The robot only moves up a level when it can walk the one before.

    python stage4_obstacles.py
"""
from dataclasses import replace

from mjlab.terrains.heightfield_terrains import HfDiscreteObstaclesTerrainCfg
from mjlab.terrains.primitive_terrains import BoxFlatTerrainCfg, BoxInvertedPyramidStairsTerrainCfg, BoxPyramidStairsTerrainCfg

from ronin_task import Stage
from stage2_uneven import FINE
from stage3_terrain import STAGE as STAGE3
from trainer import train

STAIRS = dict(step_height_range=(0.005, 0.040), step_width=0.40, platform_width=1.2, border_width=0.25)

STAGE = replace(
    STAGE3,                        # same delays, pushes and differences between robots as stage 3
    name="4_obstacles",
    start_from="3_terrain",
    iterations=5000,
    terrain=dict(
        flat=BoxFlatTerrainCfg(proportion=0.10),
        rough=replace(STAGE3.terrain["rough"], proportion=0.15),
        bumps=HfDiscreteObstaclesTerrainCfg(proportion=0.35, obstacle_height_mode="fixed", obstacle_width_range=(0.15, 0.60),
                                            obstacle_height_range=(0.005, 0.040), num_obstacles=25, platform_width=0.8, **FINE),
        steps_down=BoxPyramidStairsTerrainCfg(proportion=0.20, **STAIRS),
        steps_up=BoxInvertedPyramidStairsTerrainCfg(proportion=0.20, **STAIRS),
    ),
    foot_lift=0.060,
)

if __name__ == "__main__":
    train(STAGE)
