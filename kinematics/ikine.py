"""Numerical inverse kinematics of the Kinova Gen3: damped least squares (DLS).

Each iteration measures the pose error e = [p_d - p; e_o] and moves the joints by
    dq = J^T (J J^T + lambda^2 I)^-1 e
The damping lambda keeps dq small near singularities, where plain J^-1 would blow up.
The arm has 7 joints for 6 pose coordinates, so a pose has many solutions:
the one found is the one closest to the initial guess q0.
"""
import numpy as np

from kinematics.fkine import DH_TABLE, fkine
from kinematics.jacobian import jacobian
from kinematics.limits import CONTINUOUS, JOINT_LIMITS, LIMITED

LAMBDA = 0.05         # damping of the DLS step
TOL_POS = 1e-5        # m (0.01 mm)
TOL_ROT = 1e-4        # rad (about 0.006 deg)
MAX_ITERATIONS = 300  # per attempt
MAX_RESTARTS = 9      # extra attempts from random guesses

# Reach test: joint 2 (the shoulder) is always at this point, and the tool can be at most
# the sum of the lengths after it away from it (it is reached only with the arm straight).
SHOULDER = np.array([0.0, 0.0, -DH_TABLE[1][2]])        # (0, 0, 0.2848)
REACH = sum(abs(d) for _, _, d, _ in DH_TABLE[2:])     # 0.9271 m


def pose_error(T_d, T):
    """Error (6 values) from the pose T to the desired pose T_d: position and orientation.

    Orientation: e_o = 1/2 * sum(r_i x r_d_i) over the columns of R (Siciliano, eq. 3.85).
    It is zero when R = R_d and, for small errors, it is the rotation that takes R to R_d.
    """
    e_pos = T_d[:3, 3] - T[:3, 3]
    R, R_d = T[:3, :3], T_d[:3, :3]
    e_rot = 0.5 * sum(np.cross(R[:, i], R_d[:, i]) for i in range(3))
    return np.concatenate([e_pos, e_rot])


def keep_in_limits(q):
    """Clip joints 2, 4 and 6 to their limits and bring the continuous joints to [-pi, pi)."""
    q = q.copy()
    q[LIMITED] = np.clip(q[LIMITED], JOINT_LIMITS[LIMITED, 0], JOINT_LIMITS[LIMITED, 1])
    q[CONTINUOUS] = (q[CONTINUOUS] + np.pi) % (2 * np.pi) - np.pi
    return q


def score(e):
    """How many tolerances the pose is from the target, in the worse of position and orientation.

    Each error is divided by its own tolerance, so meters and radians are never added together.
    score < 1 means both errors are inside their tolerances.
    """
    return max(np.linalg.norm(e[:3]) / TOL_POS, np.linalg.norm(e[3:]) / TOL_ROT)


def dls(T_d, q0):
    """One DLS attempt from q0. Returns (q, ok, iterations)."""
    q = keep_in_limits(np.asarray(q0, dtype=float))
    for k in range(MAX_ITERATIONS):
        e = pose_error(T_d, fkine(q))
        if score(e) < 1:
            return q, True, k
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + LAMBDA**2 * np.eye(6), e)
        q = keep_in_limits(q + dq)
    return q, score(pose_error(T_d, fkine(q))) < 1, MAX_ITERATIONS


def ikine(T_d, q0, seed=0):
    """Joint angles q (rad) that put the tool at the pose T_d (4x4), starting from q0.

    Returns (q, ok, iterations). Always check ok: when it is False, q is only the best attempt
    (the pose is out of reach, or no solution was found inside the joint limits).
    """
    if np.linalg.norm(T_d[:3, 3] - SHOULDER) > REACH:
        return np.asarray(q0, dtype=float), False, 0  # out of reach: not even tried

    rng = np.random.default_rng(seed)  # fixed seed: the same restarts every run
    best_q, best_score, total = None, np.inf, 0
    guess = q0
    for _ in range(1 + MAX_RESTARTS):
        q, ok, iterations = dls(T_d, guess)
        total += iterations
        if ok:
            return q, True, total
        s = score(pose_error(T_d, fkine(q)))
        if s < best_score:
            best_q, best_score = q, s
        guess = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])  # new random guess
    return best_q, False, total
