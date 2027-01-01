import numpy as np
from scipy.spatial import ConvexHull
def margin(P,c):
    """cm from the weight to the nearest edge of the area under the feet, negative: outside"""
    try: h=ConvexHull(P[:,:2])
    except Exception: return -9.
    return -100*float((h.equations[:,:2]@c[:2]+h.equations[:,2]).max())
