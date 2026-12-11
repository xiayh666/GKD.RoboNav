"""Offline BEV proposals -> full-resolution local evidence -> verified drawing.

No ray-free-space map, control output or production integration. Metric coordinates
are retained. Missing local support is unknown, never negative training evidence.
"""
from dataclasses import dataclass
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
import torch
from torch import nn


class Verifier(nn.Module):
    """PointNet-style point mask; global context shared across an unordered set."""
    def __init__(self):
        super().__init__()
        self.points = nn.Sequential(nn.Linear(3, 32), nn.ReLU(), nn.Linear(32, 64), nn.ReLU())
        self.mask = nn.Sequential(nn.Linear(128, 32), nn.ReLU(), nn.Linear(32, 1))

    def forward(self, xyz):
        features = self.points(xyz)
        context = features.max(dim=1, keepdim=True).values.expand_as(features)
        return self.mask(torch.cat((features, context), dim=-1)).squeeze(-1)


def support_plane(points):
    """Robust lower-envelope fit, accepting only supported, nonvertical planes.

    Experimental thresholds: at least 12 inliers across a 2D patch; <=35deg
    support slope; 15mm fit tolerance. This is not a general terrain estimator.
    """
    if len(points) < 16:
        return None
    xy = points[:, :2]
    if np.min(np.ptp(xy, axis=0)) < .12:
        return None
    # Retain low returns in XY bins, so a dense wall cannot dominate the fit.
    cells = np.floor((xy - xy.min(axis=0)) / .10).astype(int)
    groups = {}
    for i, key in enumerate(map(tuple, cells)):
        groups.setdefault(key, []).append(i)
    low = np.array([idx[np.argmin(points[idx, 2])] for idx in groups.values()])
    floor = points[low]
    if len(floor) < 10:
        return None
    rng = np.random.default_rng(19)
    best = None
    for _ in range(48):
        sample = floor[rng.choice(len(floor), 3, replace=False)]
        design = np.column_stack((sample[:, :2], np.ones(3)))
        if abs(np.linalg.det(design)) < 1e-5:
            continue
        plane = np.linalg.solve(design, sample[:, 2])
        if np.linalg.norm(plane[:2]) > np.tan(np.deg2rad(35)):
            continue
        residual = floor[:, 2] - np.column_stack((floor[:, :2], np.ones(len(floor)))) @ plane
        inliers = np.abs(residual) < .015
        # Reject a plane above substantial lower evidence (e.g. a box top).
        if inliers.sum() < 10 or (residual < -.04).mean() > .12:
            continue
        span = np.ptp(floor[inliers, :2], axis=0)
        if min(span) < .12:
            continue
        if best is None or inliers.sum() > best[0]:
            best = (int(inliers.sum()), inliers)
    if best is None:
        return None
    selected = floor[best[1]]
    return np.linalg.lstsq(np.column_stack((selected[:, :2], np.ones(len(selected)))), selected[:, 2], rcond=None)[0]


def features(points, plane):
    out = points.copy()
    out[:, :2] -= np.median(points[:, :2], axis=0)
    out[:, 2] -= np.column_stack((points[:, :2], np.ones(len(points)))) @ plane
    return out.astype(np.float32)


def sample_points(points, size=128):
    # Stratified height sampling retains thin poles/vertical evidence without padding bias.
    ordered = np.argsort(points[:, 2], kind='stable')
    return ordered[np.linspace(0, len(points)-1, size).astype(int)]


@dataclass
class Frame:
    points: np.ndarray
    hits: np.ndarray
    origin: np.ndarray
    resolution: float
    session: str
    grid_session: str
    sequence: int
    grid_sequence: int

    def validate(self):
        if self.session != self.grid_session or self.sequence != self.grid_sequence:
            raise ValueError('candidate grid and 3D evidence must share session and sequence')
        if self.points.ndim != 2 or self.points.shape[1] != 3 or not np.isfinite(self.points).all():
            raise ValueError('invalid evidence')
        if self.hits.ndim != 2 or self.hits.size > 1_000_000 or not np.isin(self.hits, [0, 100]).all():
            raise ValueError('invalid hit grid')
        if self.origin.shape != (2,) or not np.isfinite(self.origin).all() or not .01 <= self.resolution <= 1:
            raise ValueError('invalid grid geometry')
        if np.count_nonzero(self.hits == 100) > 20_000:
            raise ValueError('offline candidate budget exceeded')
        if len(self.points) > 500_000:
            raise ValueError('offline evidence budget exceeded')


def outline(mask):
    """Emit exposed cell edges. Concavities and holes remain; no convex hull."""
    edges = []
    h, w = mask.shape
    for y, x in np.argwhere(mask):
        for dx, dy, a, b in [(0,-1,(x,y),(x+1,y)),(1,0,(x+1,y),(x+1,y+1)),(0,1,(x+1,y+1),(x,y+1)),(-1,0,(x,y+1),(x,y))]:
            nx, ny = x+dx, y+dy
            if nx < 0 or ny < 0 or nx >= w or ny >= h or not mask[ny,nx]:
                edges.append([list(map(int,a)),list(map(int,b))])
    return edges


def draw(frame, model=None, threshold=.8):
    """Two-dimensional proposals gate every 3D query and every drawn cell.

    Adjacent hit cells form candidates, but are verified locally (not a large
    bounding box); this preserves a corridor in a U-shaped structure.
    Output -1=unconfirmed, 0=locally rejected candidate, 100=confirmed obstacle.
    Neither -1 nor 0 is a planner free-space assertion.
    """
    frame.validate()
    labels, count = ndimage.label(frame.hits == 100, np.ones((3,3)))
    result = np.full(frame.hits.shape, -1, dtype=np.int16)
    tree = cKDTree(frame.points[:,:2]) if len(frame.points) else None
    candidates = []
    for label in range(1, count+1):
        cells = np.argwhere(labels == label)
        candidates.append({'id':label,'hit_cells':len(cells),'confirmed':0,'rejected':0,'unknown':0})
        stats = candidates[-1]
        for y,x in cells:
            center = frame.origin + (np.array([x,y])+.5)*frame.resolution
            ids = [] if tree is None else tree.query_ball_point(center, .45)
            local = frame.points[ids]
            plane = support_plane(local)
            if plane is None:
                stats['unknown'] += 1
                continue
            f = features(local, plane)
            inside = np.all(np.abs(local[:,:2]-center) <= frame.resolution*.5 + 1e-9,axis=1)
            if not inside.any():
                stats['unknown'] += 1
                continue
            elevated = inside & (f[:,2] > .08) & (f[:,2] < 1.5)
            geometry_positive = int(elevated.sum()) >= 3
            if model is not None and geometry_positive:
                # Bounded local network inference, then nearest-point transfer.
                index = sample_points(f)
                with torch.no_grad():
                    probabilities = model(torch.from_numpy(f[index])[None]).sigmoid()[0].numpy()
                nearest = cKDTree(f[index]).query(f)[1]
                elevated &= probabilities[nearest] >= threshold
            # Require several returns; a single isolated return cannot draw a cell.
            confirmed = int(elevated.sum()) >= 3
            if geometry_positive and model is not None and not confirmed:
                stats['unknown'] += 1
                continue
            result[y,x] = 100 if confirmed else 0
            stats['confirmed' if confirmed else 'rejected'] += 1
    mask = result == 100
    return {'data':result, 'candidates':candidates, 'edges':outline(mask),
            'confirmed_cells':int(mask.sum()),'unknown_cells':int((result==-1).sum())}
