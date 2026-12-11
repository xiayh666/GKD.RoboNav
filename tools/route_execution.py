"""Recheck the next command against the latest robot-local observation.

No actuator access, timeout extension, footprint inflation or unknown-ground veto.
"""
from route_dynamics import motion_step, stopping_displacement
from route_observations import current_grid

import math
import numpy as np


def command_is_clear(frame, config, command, velocity, period):
    """Sweep one command interval and its braking tail against observed hits."""
    try:
        live = current_grid(frame)
    except (ValueError, TypeError):
        return False
    points = []
    pair = (frame.get('denoise') or {}).get('result')
    if 'denoise' in frame:
        neural = frame.get('denoise') or {}
        expected = (frame.get('generation'), frame.get('source_epoch'), frame.get('resets', 0))
        if (neural.get('state') != 'ready' or not pair
                or (pair.get('generation'), pair.get('source_epoch'), pair.get('resets', 0)) != expected
                or not 0 <= frame['time_ns'] - pair.get('time_ns', -1) <= 300_000_000
                or pair.get('sequence', -1) > frame.get('sequence', 0)):
            return False

    grids = []
    identity = (frame.get('generation'), frame.get('source_epoch'), frame.get('resets', 0))
    if live is not None:
        grids.append(live)
    if live is None and pair and (pair.get('generation'), pair.get('source_epoch'), pair.get('resets', 0)) == identity:
        if 0 <= frame['time_ns']-pair['time_ns'] <= 300_000_000:
            grids.append(pair['grid'])
    if not grids:
        return False
    pose = np.asarray(frame['position_m'][:2], dtype=float)
    velocity, command = np.asarray(velocity, dtype=float), np.asarray(command, dtype=float)
    acceleration, radius = config['acceleration'], config['radius']
    period = min(.2, max(.01, period))
    # Discard distant cells before constructing their coordinates.
    reach = radius+max(np.linalg.norm(velocity), np.linalg.norm(command))*period
    reach += max(np.linalg.norm(velocity), np.linalg.norm(command))**2/(2*acceleration)+.2
    for grid in grids:
        resolution = grid['resolution']
        values = np.asarray(grid['data']).reshape(grid['height'], grid['width'])
        indices = np.argwhere(values == 100)
        if len(indices):
            positions = np.asarray(grid['origin'])+(indices[:, ::-1]+.5)*resolution
            near = np.linalg.norm(positions-pose, axis=1) <= reach+resolution*math.sqrt(2)
            # Half a cell diagonal accounts for the occupied cell's extent.
            points.append((positions[near], radius+resolution*math.sqrt(2)/2))
    if not points:
        return True
    speed = max(np.linalg.norm(velocity), np.linalg.norm(command))
    resolution = min(grid['resolution'] for grid in grids)
    steps=max(1,math.ceil(speed*period/(resolution*.3)))
    if steps > 20000:
        return False
    position=pose.copy()
    def collision(position):
        return any(len(occupied) and np.any(np.sum((occupied-position)**2,axis=1) <= required**2)
                   for occupied,required in points)
    if collision(position): return False
    for _ in range(steps):
        delta,velocity=motion_step(velocity,command,acceleration,period/steps)
        position += delta
        if collision(position): return False
    stop=stopping_displacement(velocity,acceleration)
    length=np.linalg.norm(stop)
    if not np.isfinite(length): return False
    steps=max(1,math.ceil(float(length)/(resolution*.3)))
    if steps > 20000: return False
    for _ in range(steps):
        position += stop/steps
        if collision(position): return False
    return True
