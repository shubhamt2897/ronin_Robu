"""Cobblestones: rows of 15 cm stones, every second row shifted, each stone at a different height."""
import numpy as np


def cobbles(rows, cols, rng):
    """Heights from 0 to 1, one value every 5 cm. A stone is 3 x 3 values. The joints between real stones are at most 1 cm wide.
    The 15 cm long sole passes over them, so only the different heights of the stones matter."""
    top = rng.uniform(0, 1, (rows // 3 + 1, cols // 3 + 2))
    r = np.arange(rows)[:, None]
    return top[r // 3, (np.arange(cols) + r // 3 % 2) // 3]
