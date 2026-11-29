"""Geometric jacobian of the Kinova Gen3, from the DH frames.

J(q) is 6x7 and is expressed in the base frame, for the tool point (pinch_site):
    [v; w] = J(q) * q_dot
rows 0-2: linear velocity of the tool (m/s); rows 3-5: angular velocity (rad/s).
"""
import numpy as np

from kinematics.fkine import frames


def jacobian(q):
    """Geometric jacobian (6x7) in the base frame, for the joint angles q (rad)."""
    T = frames(q)
    p_tool = T[-1][:3, 3]
    J = np.zeros((6, 7))
    for i in range(7):
        z = T[i][:3, 2]  # axis of joint i+1: z of the frame before it
        o = T[i][:3, 3]  # a point on that axis
        J[:3, i] = np.cross(z, p_tool - o)  # revolute joint: v = w x r
        J[3:, i] = z
    return J
