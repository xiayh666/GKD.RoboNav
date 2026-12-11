"""Track compact components of filtered, world-aligned LiDAR occupancy.

These estimates are not calibrated collision probabilities; consumers must
retain current-hit collision checks for every observed component.
"""
import numpy as np
from scipy.ndimage import binary_dilation, find_objects, label
from scipy.optimize import linear_sum_assignment


def moving_tracks(tracks):
    """Select motion-confirmed tracks; all current hits remain in the grid."""
    return [track for track in tracks if track['hits'] >= 4 and np.linalg.norm(track['velocity']) >= .2]


class ObstacleTracker:
    def __init__(self, max_age=.5, max_extent=1.5):
        self.max_age = max_age
        self.max_extent = max_extent
        self.tracks = []
        self.time_ns = None
        self.next_id = 1

    def update(self, grid, time_ns):
        w, h, res = grid['width'], grid['height'], grid['resolution']
        data = np.asarray(grid['data']).reshape(h, w)
        origin = np.asarray(grid['origin'], dtype=float)
        if (not isinstance(time_ns, int) or not np.isfinite(res) or res <= 0
                or origin.shape != (2,) or not np.isfinite(origin).all()):
            raise ValueError('invalid obstacle observation')
        if self.time_ns is not None and time_ns <= self.time_ns:
            raise ValueError('nonmonotonic obstacle observation')
        dt = 0. if self.time_ns is None else (time_ns-self.time_ns)*1e-9
        if dt > self.max_age:
            self.tracks.clear()
        occupied = data == 100
        # Group sparse returns before association; the original occupied cells
        # remain the source of centroids and extents.
        components, _ = label(binary_dilation(occupied, iterations=2), np.ones((3, 3)))
        detections = []
        for component, bounds in enumerate(find_objects(components), 1):
            if bounds is None:
                continue
            y, x = np.nonzero((components[bounds] == component)&occupied[bounds])
            y += bounds[0].start
            x += bounds[1].start
            if not len(x):
                continue
            xy = origin+(np.column_stack((x, y))+.5)*res
            extent = np.ptp(xy, axis=0)+res
            if np.max(extent) > self.max_extent:
                continue
            center = (xy.min(axis=0)+xy.max(axis=0))/2
            radius = max(res/2, float(np.linalg.norm(extent)/2))
            detections.append((center, radius))
        predicted = [track['position']+track['velocity']*((time_ns-track['observed_ns'])*1e-9) for track in self.tracks]
        pairs = []
        if predicted and detections:
            distance = np.linalg.norm(np.asarray(predicted)[:, None, :]-np.asarray([d[0] for d in detections])[None, :, :], axis=2)
            rows, cols = linear_sum_assignment(distance)
            pairs = [(int(i), int(j)) for i, j in zip(rows, cols) if distance[i, j] <= .35+3.*dt]
        used_detections = set()
        for i, j in pairs:
            track = self.tracks[i]
            position, radius = detections[j]
            track['history'].append((time_ns, position.copy()))
            track['history'] = [(t,p) for t,p in track['history'] if (time_ns-t)*1e-9 <= 1.]
            if len(track['history']) >= 4:
                times=np.array([(t-time_ns)*1e-9 for t,_ in track['history']])
                if np.ptp(times) >= .4:
                    centered=times-times.mean()
                    observations=np.array([p for _,p in track['history']])
                    track['velocity']=(centered[:,None]*(observations-observations.mean(axis=0))).sum(axis=0)/np.sum(centered**2)
            track.update(position=position, radius=radius, observed_ns=time_ns, hits=track['hits']+1)
            used_detections.add(j)
        for j, (position, radius) in enumerate(detections):
            if j not in used_detections:
                self.tracks.append({'id':self.next_id, 'position':position, 'velocity':np.zeros(2),
                                    'radius':radius, 'observed_ns':time_ns, 'hits':1,
                                    'history':[(time_ns,position.copy())]})
                self.next_id += 1
        self.tracks = [track for track in self.tracks if (time_ns-track['observed_ns'])*1e-9 <= self.max_age]
        self.time_ns = time_ns
        return [{'id':track['id'], 'position':track['position'].tolist(),
                 'velocity':track['velocity'].tolist(), 'radius':track['radius'],
                 'observed_ns':track['observed_ns'], 'hits':track['hits']} for track in self.tracks]
