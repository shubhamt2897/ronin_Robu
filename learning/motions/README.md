# Human walking recordings

Motion capture of people walking, to be fitted to Ronin (retargeting: same movement on another body).

| Folder | Person | Recordings |
|---|---|---|
| `cmu/007` | 7 | walk, slow walk (04, 05), brisk walk (12) |
| `cmu/008` | 8 | walk, slow walk (04, 11), long steps |
| `cmu/035` | 35 | walk, run |

`cmu/list.txt` names every recording. Format: BVH (a skeleton and its joint angles over time).

**Source:** Carnegie Mellon University Graphics Lab Motion Capture Database, mocap.cs.cmu.edu, created with funding from NSF EIA-0196217.
BVH conversion by Bruce Hahne, copy from [una-dinosauria/cmu-mocap](https://github.com/una-dinosauria/cmu-mocap). Terms of use: `cmu/READMEFIRST.txt`.

The recordings are not in git, and neither are the movements fitted from them (`learning_v2/human_walk.npz`, `getup/imitation/*.npz`).
Make `human_walk.npz` again with `tools/fit_human_walk.py` and `tools/slow_human_walk.py`. It is only needed for training with `human_like`, not for the player.

Download the recordings again:

```bash
git clone --depth 1 --filter=blob:none --sparse https://github.com/una-dinosauria/cmu-mocap.git
cd cmu-mocap && git sparse-checkout set data/007 data/008 data/035
```
