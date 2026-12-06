"""Bounded LiDAR likelihood-field matching against the static scan-height prior."""
from dataclasses import dataclass
from itertools import product

import numpy as np
from scipy.ndimage import binary_erosion, distance_transform_edt, map_coordinates

from .navigation import wrap


@dataclass
class Match:
    pose: np.ndarray
    inliers: float
    score: float


class ScanMatcher:
    def __init__(self, grid):
        self.grid = grid
        boundary = grid.occupied & ~binary_erosion(grid.occupied)
        self.field = distance_transform_edt(~boundary)*grid.resolution
        self.offsets = np.array(list(product(range(-2,3),repeat=3)),dtype=float)

    def search(self, points, center, steps, prior):
        offsets = self.offsets*steps
        poses = center+offsets
        x,y = points.T
        c,s = np.cos(poses[:,2,None]),np.sin(poses[:,2,None])
        u = (poses[:,0,None]+c*x-s*y-self.grid.origin[0])/self.grid.resolution-.5
        v = (poses[:,1,None]+s*x+c*y-self.grid.origin[1])/self.grid.resolution-.5
        distances = map_coordinates(self.field,[v,u],order=1,mode='constant',cval=.20)
        costs = np.minimum(distances,.15).mean(axis=1)
        delta = poses-prior
        delta[:,2] = wrap(delta[:,2])
        regularizer = .014*(np.linalg.norm(delta[:,:2],axis=1)+.6*np.abs(delta[:,2]))
        best = np.argmin(costs+regularizer)
        return Match(poses[best], float(np.mean(distances[best] < .095)), float(costs[best]))

    def match(self, points, prediction, wide=False):
        if len(points) < 45:
            return None
        angles = np.arctan2(points[:,1],points[:,0])
        sectors = np.unique(np.floor((angles+np.pi)/(.5*np.pi)).astype(int)%4)
        if len(sectors) < 3:
            return None
        coarse = (.10,.10,.115) if wide else (.035,.035,.048)
        candidate = self.search(points,prediction,coarse,prediction)
        candidate = self.search(points,candidate.pose,(.013,.013,.017),prediction)
        candidate = self.search(points,candidate.pose,(.005,.005,.007),prediction)
        candidate.pose[2] = wrap(candidate.pose[2])
        if candidate.inliers < .62 or candidate.score > .072:
            return None
        return candidate
