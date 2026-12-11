"""Select collision observations without allowing historical hits to override live input."""
import math


def current_grid(frame):
    """None means legacy producer; a present but malformed live grid is an error."""
    # An explicitly configured neural stage owns obstacle selection. Pending
    # inference must not silently bypass it through current raw observations.
    if 'denoise' in frame:
        return None
    if 'current_obstacle_grid' not in frame:
        return None
    grid = frame['current_obstacle_grid']
    if not isinstance(grid, dict):
        raise ValueError('missing current collision observations')
    w, h, r = grid.get('width'), grid.get('height'), grid.get('resolution')
    if (type(w) is not int or type(h) is not int or min(w, h) <= 0 or w*h > 250000
            or not isinstance(r, (float, int)) or not math.isfinite(r) or not .025 <= r <= 1
            or len(grid.get('origin', [])) != 2
            or not all(math.isfinite(v) for v in grid['origin'])
            or len(grid.get('data', [])) != w*h
            or any(v not in (-1, 0, 100) for v in grid['data'])):
        raise ValueError('invalid current collision observations')
    return grid
