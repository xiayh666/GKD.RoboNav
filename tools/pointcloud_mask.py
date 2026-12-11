"""Robot-centred self-return exclusion after neural inference, before display and planning."""
import math
import numpy as np
from scipy.spatial.transform import Rotation


def exclude_near_returns(frame, radius, mount_translation=(0.,0.,0.), mount_rotation=(0.,0.,0.)):
    if not math.isfinite(radius) or not 0 <= radius <= 2:
        raise ValueError('invalid point cloud ignore radius')
    if radius == 0 or frame.get('state') != 'tracking':
        return frame
    result = dict(frame)
    pose = Rotation.from_quat(frame['orientation_xyzw'])
    robot = pose * Rotation.from_rotvec(mount_rotation).inv()
    center = np.asarray(frame['position_m']) - robot.apply(mount_translation)
    radius2 = radius*radius
    for name in ('grid', 'current_obstacle_grid', 'local_grid', 'global_grid'):
        grid = frame.get(name)
        if grid is None:
            continue
        data = np.asarray(grid['data'],dtype=np.int16).copy().reshape(grid['height'],grid['width'])
        y,x = np.mgrid[:grid['height'],:grid['width']]
        dx = grid['origin'][0]+(x+.5)*grid['resolution']-center[0]
        dy = grid['origin'][1]+(y+.5)*grid['resolution']-center[1]
        # Excluded cells become unknown, never free-space evidence.
        data[dx*dx+dy*dy < radius2] = -1
        result[name] = {**grid,'data':data.ravel().tolist()}
    evidence = frame.get('denoise_evidence')
    if evidence is not None:
        result['denoise_evidence'] = {**evidence, 'points':[
            p for p in evidence['points']
            if (p[0]-center[0])**2+(p[1]-center[1])**2 >= radius2]}
    result['pointcloud'] = [p for p in frame.get('pointcloud',[])
        if (p[0]-center[0])**2+(p[1]-center[1])**2 >= radius2]
    return result


def filter_density(frame, radius, min_neighbors):
    """Radius outlier filter on complete 3D evidence, excluding the query itself."""
    if not math.isfinite(radius) or not .01 <= radius <= 2 or type(min_neighbors) is not int or not 0 <= min_neighbors <= 100:
        raise ValueError('invalid density filter configuration')
    evidence = frame.get('denoise_evidence')
    if min_neighbors == 0 or frame.get('state') != 'tracking' or not evidence or not evidence.get('complete'):
        return frame
    from scipy.spatial import cKDTree
    points = np.asarray(evidence['points'], dtype=float).reshape(-1,3)
    if len(points):
        counts = cKDTree(points).query_ball_point(points, radius, return_length=True, workers=2)-1
        points = points[counts >= min_neighbors]
    result = dict(frame)
    result['denoise_evidence'] = {**evidence,'points':points.tolist()}
    # Reproject only supported hits. Removed hits become unknown, not free.
    for name in ('grid','current_obstacle_grid','local_grid','global_grid'):
        grid = frame.get(name)
        if grid is None: continue
        data = np.asarray(grid['data'],dtype=np.int16).copy()
        supported = np.zeros(len(data),dtype=bool)
        if len(points):
            xy = np.floor((points[:,:2]-grid['origin'])/grid['resolution']).astype(int)
            inside=(xy[:,0]>=0)&(xy[:,1]>=0)&(xy[:,0]<grid['width'])&(xy[:,1]<grid['height'])
            supported[xy[inside,1]*grid['width']+xy[inside,0]]=True
        data[(data==100)&~supported]=-1
        result[name]={**grid,'data':data.tolist()}
    # Display points are centroids, so use proximity to retained evidence.
    cloud = np.asarray(frame.get('pointcloud',[]),dtype=float).reshape(-1,3)
    if len(cloud) and len(points):
        distances,_ = cKDTree(points).query(cloud,distance_upper_bound=radius)
        cloud=cloud[np.isfinite(distances)]
    elif not len(points): cloud=np.empty((0,3))
    result['pointcloud']=cloud.tolist()
    return result


def postprocess_neural(value, ignore_radius, density_radius, min_neighbors,
                       mount_translation=(0.,0.,0.), mount_rotation=(0.,0.,0.)):
    """Filter only neural survivors using that inference frame's exact evidence."""
    public = {k:v for k,v in value.items() if k != '_input_frame'}
    if value.get('state') != 'ready' or not value.get('result'):
        return public
    pair = value['result']
    source = value.get('_input_frame')
    if ignore_radius == 0 and min_neighbors == 0:
        return public
    if source is None:
        return {'state':'unavailable','reason':'postfilter_evidence_unavailable','result':None}
    grid=pair['grid']
    points=np.asarray(source['denoise_evidence']['points'],dtype=float).reshape(-1,3)
    if len(points):
        xy=np.floor((points[:,:2]-grid['origin'])/grid['resolution']).astype(int)
        inside=(xy[:,0]>=0)&(xy[:,1]>=0)&(xy[:,0]<grid['width'])&(xy[:,1]<grid['height'])
        indices=np.flatnonzero(inside)
        data=np.asarray(grid['data']).reshape(grid['height'],grid['width'])
        indices=indices[data[xy[indices,1],xy[indices,0]]==100]
        points=points[indices]
    stage={**source,'grid':grid,'denoise_evidence':{**source['denoise_evidence'],'points':points.tolist()}}
    stage=exclude_near_returns(stage,ignore_radius,mount_translation,mount_rotation)
    stage=filter_density(stage,density_radius,min_neighbors)
    kept=sum(v==100 for v in stage['grid']['data'])
    updated={**pair,'grid':stage['grid'],'kept_hit_cells':kept,
             'removed_cells':pair['raw_hit_cells']-kept}
    return {**public,'result':updated}
