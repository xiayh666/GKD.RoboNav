"""Training-only corridor geometry, symmetric centering and braking rewards."""
import math
import numpy as np

BASE_FAMILIES = ['center_straight', 'center_turn', 'center_zigzag']
PASSAGE_FAMILIES = ['short_passage', 'partial_wall', 'wall_object', 'open_goal']


def passage_case(rng, radius=.312, family='short_passage', difficulty=1.):
    """Finite constrictions with genuinely open approaches/exits, or empty space."""
    if family == 'open_goal':
        start = rng.uniform(-4.5, 4.5, 2)
        distance = float(rng.choice([.6, 1.5, 4., 8.])*rng.uniform(.7, 1.3))
        angle = rng.uniform(-math.pi, math.pi)
        goal = np.clip(start+distance*np.array([math.cos(angle), math.sin(angle)]), -6., 6.)
        return {'name':family, 'world':{}, 'start':start.tolist(), 'route':[goal.tolist()],
                'yaw':float(rng.uniform(-math.pi,math.pi))}
    width = float(rng.uniform(.65-.2*difficulty, 1.1))
    length = float(rng.uniform(.4, 2.6))
    left, right = -length/2, length/2
    approach, exit = float(rng.uniform(1.,2.8)), float(rng.uniform(1.,2.8))
    line = np.array([[left-approach,0.], [right+exit,0.]])
    lower = [left, -width-.35, right, -width]
    upper = [left, width, right, width+rng.uniform(.2,.7)]
    circles = []
    if family != 'short_passage':
        lower[0], lower[2] = line[0,0]-.6, line[1,0]+.6
    if family == 'wall_object':
        if rng.integers(2):
            size = float(rng.uniform(.25,.8))
            circles = [[rng.uniform(left,right), width+size, size]]
            boxes = [lower]
        else:
            upper[0],upper[2] = -rng.uniform(.2,.6), rng.uniform(.2,.6)
            boxes = [lower,upper]
    elif family in ['short_passage','partial_wall']:
        boxes = [lower,upper]
    else:
        raise ValueError('Unknown passage family')
    # Apply the same rigid reflection/quarter-turn to route and all real geometry.
    transform = np.diag(rng.choice([-1.,1.],size=2))
    if rng.integers(2): transform = transform[:,::-1]
    transformed = []
    for x0,y0,x1,y1 in boxes:
        corners = np.array([[x0,y0],[x0,y1],[x1,y0],[x1,y1]])@transform.T
        transformed.append([*corners.min(axis=0),*corners.max(axis=0)])
    world = {'boxes':transformed, 'circles':[[*(transform@np.array([x,y])),r] for x,y,r in circles]}
    start = line[0]+np.array([0.,rng.uniform(-.6,.6)*(width-radius)])
    # Authored entrance/exit waypoints make traversal explicit: driving around
    # the finite walls to the final goal must not count as learning this passage.
    route = np.array([[left,0.],[right,0.],line[-1]])@transform.T
    return {'name':family, 'world':world, 'start':(transform@start).tolist(),
            'route':route.tolist(), 'centerline':(line@transform.T).tolist(),
            'half_width':width, 'yaw':float(rng.uniform(-math.pi,math.pi))}


def line_offset(position, line):
    line = np.asarray(line, dtype=float)
    starts, delta = line[:-1], np.diff(line, axis=0)
    t = np.clip(np.sum((position-starts)*delta, axis=1)/np.maximum(np.sum(delta**2, axis=1), 1e-12), 0., 1.)
    return float(np.linalg.norm(starts+t[:, None]*delta-position, axis=1).min())


def corridor_boxes(line, half_width, half=7.5):
    """Exact complement of an axis-aligned polyline's square-capped corridor."""
    line = np.asarray(line, dtype=float)
    rectangles = []
    for a, b in zip(line[:-1], line[1:]):
        if abs(a[0]-b[0])>1e-8 and abs(a[1]-b[1])>1e-8:
            raise ValueError('Corridor segments must be axis aligned')
        rectangles.append([*np.minimum(a, b)-half_width, *np.maximum(a, b)+half_width])
    rectangles = np.asarray(rectangles)
    xs = np.unique(np.r_[-half, half, rectangles[:, [0, 2]].ravel()])
    ys = np.unique(np.r_[-half, half, rectangles[:, [1, 3]].ravel()])
    if xs[0]<-half or xs[-1]>half or ys[0]<-half or ys[-1]>half:
        raise ValueError('Corridor exceeds world limits')
    x, y = np.meshgrid((xs[:-1]+xs[1:])/2, (ys[:-1]+ys[1:])/2)
    free = np.any((x[..., None]>rectangles[:, 0])&(x[..., None]<rectangles[:, 2])&
                  (y[..., None]>rectangles[:, 1])&(y[..., None]<rectangles[:, 3]), axis=2)
    occupied = ~free
    boxes = []
    for row in range(len(ys)-1):
        for col in range(len(xs)-1):
            if not occupied[row, col]:
                continue
            end = col+1
            while end<occupied.shape[1] and occupied[row, end]:
                end += 1
            bottom = row+1
            while bottom<occupied.shape[0] and np.all(occupied[bottom, col:end]):
                bottom += 1
            occupied[row:bottom, col:end] = False
            boxes.append([xs[col], ys[row], xs[end], ys[bottom]])
    return np.asarray(boxes).tolist()


def corridor_case(rng, radius=.312, family=None, difficulty=1., incoming=False, expanded=False):
    family = family or (rng.choice(BASE_FAMILIES+PASSAGE_FAMILIES) if expanded else rng.choice(BASE_FAMILIES, p=[.4,.4,.2]))
    if family in PASSAGE_FAMILIES:
        return passage_case(rng,radius,family,difficulty)
    half_width = float(rng.uniform(.65-.2*difficulty, 1.1))
    length = float(rng.uniform(3.2, 5.5))
    if family == 'center_straight':
        line = np.array([[-length, 0.], [length, 0.]])
    elif family == 'center_turn':
        line = np.array([[-length, 0.], [0., 0.], [0., rng.uniform(3.2, 5.5)]])
    elif family == 'center_zigzag':
        offset = float(rng.uniform(1.5, 2.5))
        line = np.array([[-length, -offset], [0., -offset], [0., offset], [length, offset]])
    else:
        raise ValueError('Unknown behavior family')
    if rng.integers(2):
        line = line[:, ::-1].copy()
    line *= rng.choice([-1., 1.], size=2)
    normal = np.array([-(line[1]-line[0])[1], (line[1]-line[0])[0]])
    normal /= np.linalg.norm(normal)
    start = line[0]+normal*rng.uniform(-.75, .75)*(half_width-radius)
    case = {'name': family, 'world': {'boxes': corridor_boxes(line, half_width)},
            'start': start.tolist(), 'route': line[1:].tolist(), 'centerline': line.tolist(),
            'half_width': half_width, 'yaw': float(rng.uniform(-math.pi, math.pi))}
    if incoming and family in ['center_turn','center_zigzag'] and rng.random()<.7:
        from sac_training.environment import World
        junction = int(rng.integers(1, len(line)-1))
        direction = line[junction]-line[junction-1]
        direction /= np.linalg.norm(direction)
        normal = np.array([-direction[1],direction[0]])
        start = line[junction]-direction*rng.uniform(.08,1.5)+normal*rng.uniform(-.2,.2)*(half_width-radius)
        speed = float(rng.uniform(.25,1.6))
        world = World(**case['world'])
        while world.swept_clearance(start,start+direction*(speed*.15+speed**2/3))<=radius+.04:
            speed *= .8
        case.update(start=start.tolist(), initial_velocity_world=(direction*speed).tolist(),
                    initial_command_world=(direction*speed).tolist(), initial_policy_turn_rate=float(rng.uniform(-1.,1.)),
                    initial_waypoint_index=junction if np.linalg.norm(start-line[junction])<=.3 else junction-1)
    return case


def shaping(world, position, velocity, radius, acceleration, dt, centerline=None, half_width=None):
    gap = world.clearance(position)-radius
    speed = float(np.linalg.norm(velocity))
    # Parallel side walls do not impose a stopping distance along the travel direction.
    stopping_end = position+velocity*(.15+speed/(2*acceleration))
    braking_gap = world.swept_clearance(position, stopping_end)-radius if speed>.03 else gap
    braking_risk = float(np.clip((.10-braking_gap)/.10, 0., 3.))
    near_wall = float(np.clip((.10-gap)/.10, 0., 3.))
    offset = line_offset(position, centerline) if centerline is not None else 0.
    normalized = offset/max(.08, half_width-radius) if half_width is not None else 0.
    cost = dt*(2.5*min(normalized, 2.)**2+4.*braking_risk**2+1.5*near_wall**2)
    return {'cost': cost, 'offset_m': offset, 'normalized_offset': normalized,
            'braking_risk': braking_risk, 'braking_gap_m': braking_gap}
