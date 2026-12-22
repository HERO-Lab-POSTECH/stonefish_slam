from pathlib import Path
from types import SimpleNamespace
import os
import numpy as np
import cell_metrics as prs

class Geometry:
    def __init__(self,inputs):
        with np.load(inputs) as z:
            self.key_min=z['key_min']
            self.shape=z['shape']
            self.resolution=float(z['resolution'])
            self.xy=(z['x'],z['y'])
    def column_centers(self):
        return self.xy

def read_truth(path, geom):
    with np.load(path) as z:
        return dict(t_star=z['t_star'], R=dict(R_all=z['R_all'],R_E=z['R_E']))

sm=SimpleNamespace(IN=os.environ['KRIT_MAP_REFERENCE'],
    hp=SimpleNamespace(first_geom=Geometry,truth=read_truth))
PLAN = {'ar6': (-10.0, 10.0, -6.0, 18.0), 'br6': (-7.0, 8.0, 3.0, 18.0)}


def rect_mask(geom, x0, x1, y0, y1):
    ix, iy = np.meshgrid(np.arange(geom.shape[0]), np.arange(geom.shape[1]), indexing='ij')
    xc = (geom.key_min[0] + ix + 0.5) * geom.resolution
    yc = (geom.key_min[1] + iy + 0.5) * geom.resolution
    return ((xc >= x0) & (xc <= x1) & (yc >= y0) & (yc <= y1)).reshape(-1)


def regions(geom, tr, rec):
    x0, x1, y0, y1 = PLAN[rec]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    R_all = tr['R']['R_all'].reshape(-1)
    return {'plan': rect_mask(geom, x0, x1, y0, y1) & R_all,
            'plan15': rect_mask(geom, cx - 7.5, cx + 7.5, cy - 7.5, cy + 7.5) & R_all,
            'R_all': R_all, 'R_E': tr['R']['R_E'].reshape(-1)}


