"""Shared kinematic response model; physical chassis response requires separate validation."""
import math
import numpy as np


def motion_step(velocity, target, acceleration, duration):
    """Exact constant-target acceleration-limited response over one interval.

    Supports (...,2) arrays; returns displacement and final physical velocity.
    Command slew is a separate actuator setpoint constraint, applied by the caller.
    """
    velocity, target = np.asarray(velocity,dtype=float), np.asarray(target,dtype=float)
    if not math.isfinite(acceleration) or acceleration <= 0 or not math.isfinite(duration) or duration < 0:
        raise ValueError('invalid motion interval')
    delta = target-velocity
    length = np.linalg.norm(delta,axis=-1,keepdims=True)
    reach = np.minimum(duration,length/acceleration)
    change = delta*np.minimum(1.,acceleration*duration/np.maximum(length,1e-300))
    return velocity*duration+change*(duration-.5*reach), velocity+change


def stopping_displacement(velocity, acceleration):
    velocity=np.asarray(velocity,dtype=float)
    with np.errstate(over='ignore',invalid='ignore'):
        return velocity*(np.linalg.norm(velocity,axis=-1,keepdims=True)/(2*acceleration))
