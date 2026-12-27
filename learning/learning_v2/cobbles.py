"""Cobblestones: rows of 15 cm stones with joints between them, each stone at a different height."""
import numpy as np


def cobbles(rows, cols, rng):
    """Heights from 0 (joint) to 1 (highest stone), one value every 5 cm. A stone is 3 x 3 values, every second row is shifted."""
    z = np.zeros((rows, cols))
    top = rng.uniform(0.4, 1.0, (rows // 3 + 1, cols // 3 + 2))
    for i in range(rows):
        if i % 3:
            j = np.arange(cols) + i // 3 % 2
            z[i] = np.where(j % 3 > 0, top[i // 3, j // 3], 0)
    return z
