"""Cobblestones as a ground type for mjlab, for the GPU stages."""
import uuid
from dataclasses import dataclass

import mujoco
import numpy as np
from mjlab.terrains.terrain_generator import SubTerrainCfg, TerrainGeometry, TerrainOutput

from cobbles import cobbles


@dataclass(kw_only=True)
class CobblestoneTerrainCfg(SubTerrainCfg):
    height_range: tuple = (0.0, 0.025)      # m, the highest stones at the easiest and at the hardest level

    def function(self, difficulty, spec, rng):
        a, b = self.height_range
        top, n = max(a + difficulty * (b - a), 0.0005), [round(s / 0.05) for s in self.size]
        z = cobbles(n[1], n[0], rng)
        x, y = (np.linspace(-s / 2, s / 2, k) for s, k in zip(self.size, n))
        r = np.hypot(*np.meshgrid(x, y))
        z *= np.clip((r - 0.18) / 0.12, 0, 1)                                   # level where the robots start
        z[[0, -1]] = z[:, [0, -1]] = 0
        z /= z.max()                                                            # MuJoCo expects 0 to 1
        f = spec.add_hfield(name="cobbles_" + uuid.uuid4().hex, size=[self.size[0] / 2, self.size[1] / 2, top, 0.05],
                            nrow=n[1], ncol=n[0], userdata=z.astype(np.float32).ravel().tolist())
        middle = [self.size[0] / 2, self.size[1] / 2, 0]
        g = spec.body("terrain").add_geom(type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname=f.name, pos=middle)
        return TerrainOutput(origin=np.array(middle, float), geometries=[TerrainGeometry(geom=g, hfield=f)])
