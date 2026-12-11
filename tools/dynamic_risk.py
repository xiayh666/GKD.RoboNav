"""Pointwise collision probabilities for isotropic Gaussian obstacle predictions.

This analytical single-mode model is an experimental DRA building block, not
the paper's general multimodal Monte Carlo implementation.
"""
import numpy as np
from scipy.special import chndtr


def collision_probability(positions, obstacle_predictions, robot_radius):
    """Compute independent-obstacle joint collision probability at each pose.

    positions has shape (samples, steps, 2). Each prediction provides 'mean'
    (steps, 2), isotropic 'sigma' (steps,), and physical 'radius'.
    """
    points = np.asarray(positions, dtype=float)
    if points.ndim != 3 or points.shape[-1] != 2 or not np.isfinite(points).all() or not np.isfinite(robot_radius) or robot_radius < 0:
        raise ValueError('invalid robot prediction')
    survival = np.ones(points.shape[:2])
    for obstacle in obstacle_predictions:
        mean = np.asarray(obstacle['mean'], dtype=float)
        sigma = np.asarray(obstacle['sigma'], dtype=float)
        radius = float(obstacle['radius'])
        if (mean.shape != points.shape[1:] or sigma.shape != points.shape[1:2]
                or not np.isfinite(mean).all() or not np.isfinite(sigma).all()
                or np.any(sigma <= 0) or not np.isfinite(radius) or radius < 0):
            raise ValueError('invalid obstacle prediction')
        distance2 = np.sum((points-mean[None, :, :])**2, axis=-1)
        variance = sigma[None, :]**2
        p = chndtr((radius+robot_radius)**2/variance, 2., distance2/variance)
        if not np.isfinite(p).all():
            raise ValueError('dynamic collision probability is not finite')
        survival *= 1.-np.clip(p, 0., 1.)
    return np.clip(1.-survival, 0., 1.)


def risk_cost(probabilities, soft_weight, hard_weight, threshold):
    probabilities = np.asarray(probabilities, dtype=float)
    if (not np.isfinite(probabilities).all() or np.any((probabilities < 0)|(probabilities > 1))
            or not np.isfinite([soft_weight, hard_weight, threshold]).all()
            or min(soft_weight, hard_weight) < 0 or not 0 <= threshold <= 1):
        raise ValueError('invalid risk parameters')
    return np.sum(soft_weight*probabilities+hard_weight*(probabilities > threshold), axis=-1)


def predict_tracks(tracks, time_ns, future_times):
    """Constant-velocity single-Gaussian prediction with conservative growth.

    The uncertainty is an engineering prior, not a calibrated probability.
    """
    if tracks is None or not isinstance(tracks, list) or len(tracks) > 64:
        raise ValueError('dynamic tracks unavailable or over capacity')
    times = np.asarray(future_times, dtype=float)
    if times.ndim != 1 or not np.isfinite(times).all() or np.any(times < 0):
        raise ValueError('invalid prediction times')
    predictions=[]
    for track in tracks:
        position=np.asarray(track['position'],dtype=float)
        velocity=np.asarray(track['velocity'],dtype=float)
        radius=float(track['radius'])
        age=(time_ns-track['observed_ns'])*1e-9
        if (position.shape != (2,) or velocity.shape != (2,) or not np.isfinite(position).all()
                or not np.isfinite(velocity).all() or not np.isfinite(radius)
                or radius < 0 or not 0 <= age <= .5):
            raise ValueError('invalid or stale dynamic track')
        future=age+times
        predictions.append({'mean':position[None,:]+future[:,None]*velocity[None,:],
                            'sigma':.12+.3*future,'radius':radius})
    return predictions
