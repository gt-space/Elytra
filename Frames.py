"""Changing between the axes of SpaceShot and RocketPy.

SpaceShot has its body X axis along the rocket and RocketPy has its Z axis there, so the numbers of a
vector in body axes move over by one place. Launch axes are east, north and up in both."""

import numpy as np

import CONFIGURATION as CONFIG


# ---- Attitude at the Start ---- #
# Turning the nose up from the east is a turn about -Y, which points south
HALF_ANGLE = np.radians(CONFIG.INCLINATION) / 2.0
ATTITUDE = np.array([np.cos(HALF_ANGLE), 0.0, -np.sin(HALF_ANGLE), 0.0])


def rotation_matrix(quaternion):
    """From body axes to launch axes, for a quaternion with its scalar first."""

    w, x, y, z = np.asarray(quaternion) / np.linalg.norm(quaternion)

    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def to_rocketpy(vector):
    return np.array([vector[1], vector[2], vector[0]])


def from_rocketpy(vector):
    return np.array([vector[2], vector[0], vector[1]])


def quaternion_to_rocketpy(quaternion):
    return multiply(quaternion, [0.5, 0.5, 0.5, 0.5])


def quaternion_from_rocketpy(quaternion):
    return multiply(quaternion, [0.5, -0.5, -0.5, -0.5])


def multiply(p, q):
    """The quaternion for one turn after another."""

    return np.array([
        p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3],
        p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2],
        p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1],
        p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0],
    ])
