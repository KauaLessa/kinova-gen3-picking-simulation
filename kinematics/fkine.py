"""Forward kinematics of the Kinova Gen3 (7 DOF, spherical wrist) with classic DH parameters.

Convention: classic (standard) Denavit-Hartenberg, A_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha).
Table: Kinova Gen3 User Guide R07, table 94 (7 DOF with spherical wrist).
Units: meters and radians.
Frames: from the robot base frame to the tool frame. The last DH frame (the tool interface)
coincides with the pinch_site of the MuJoCo model.
"""
import numpy as np

PI = np.pi

# One row per transform: (alpha, a, d, theta_offset), with theta = q_i + theta_offset.
# Row 0 is fixed (base frame, no joint). Rows 1 to 7 belong to joints 1 to 7.
DH_TABLE = [
    (PI,     0.0, 0.0,                0.0),  # 0: base
    (PI / 2, 0.0, -(0.1564 + 0.1284), 0.0),  # 1
    (PI / 2, 0.0, -(0.0054 + 0.0064), PI),   # 2
    (PI / 2, 0.0, -(0.2104 + 0.2104), PI),   # 3
    (PI / 2, 0.0, -(0.0064 + 0.0064), PI),   # 4
    (PI / 2, 0.0, -(0.2084 + 0.1059), PI),   # 5
    (PI / 2, 0.0, 0.0,                PI),   # 6
    (PI,     0.0, -(0.1059 + 0.0615), PI),   # 7: up to the tool interface
]


def dh_matrix(alpha, a, d, theta):
    """Homogeneous transform (4x4) of one classic DH row: Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def frames(q):
    """The 8 DH frames in the base frame, for the joint angles q (7 values, rad).

    frames[0] is the frame after the fixed base row; joint i turns about the z axis of frames[i-1].
    frames[7] is the tool frame.
    """
    if len(q) != len(DH_TABLE) - 1:
        raise ValueError(f"expected {len(DH_TABLE) - 1} joint angles, got {len(q)}")
    alpha, a, d, offset = DH_TABLE[0]
    T = dh_matrix(alpha, a, d, offset)  # base row: fixed, no joint angle
    result = [T]
    for qi, (alpha, a, d, offset) in zip(q, DH_TABLE[1:]):
        T = T @ dh_matrix(alpha, a, d, qi + offset)
        result.append(T)
    return result


def fkine(q):
    """Pose of the tool in the base frame (4x4 matrix) for the joint angles q (7 values, rad)."""
    return frames(q)[-1]
