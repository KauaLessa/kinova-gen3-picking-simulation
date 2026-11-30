"""Manipulability measures of a jacobian, from its singular values.

The singular values sigma_1 >= ... >= sigma_6 of J say how much tool velocity one unit of joint
velocity gives in each of 6 independent directions. When one of them reaches 0, there is a tool
direction that no joint velocity can produce: the robot is at a singularity.
"""
import numpy as np


def manipulability(J):
    """(w, kappa, sigma_min) of the jacobian J.

    w = sigma_1 * ... * sigma_6, which is equal to sqrt(det(J J^T)). The product of the singular
    values is used because at a singularity det(J J^T) comes out as rounding noise around 0,
    sometimes negative, and its square root would be NaN. Singular values are never negative.
    kappa = sigma_max / sigma_min (infinite at a singularity).
    """
    sigma = np.linalg.svd(J, compute_uv=False)  # sorted from the largest to the smallest
    w = np.prod(sigma)
    sigma_min = sigma[-1]
    kappa = sigma[0] / sigma_min if sigma_min > 0 else np.inf
    return w, kappa, sigma_min
