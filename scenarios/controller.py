"""Resolved-rate control of the Kinova Gen3 with joint velocity commands.

    q_dot = J^+(q) (v_d + K e)
v_d: desired tool velocity (6 values: linear, angular); e: pose error (pose_error of ikine.py);
K: gain (1/s) that pulls the tool back to the reference, so the error decays as e^(-K t).

What the controller does at the limits (limit_velocities):
  - speed: if a joint would go faster than its limit, the whole q_dot vector is scaled down by the
    same factor. The tool keeps its direction and only goes slower; the feedback recovers the lag.
  - position: a joint closer than LIMIT_MARGIN to a limit and moving toward it is stopped.
"""
import time

import mujoco
import numpy as np

from kinematics.fkine import fkine
from kinematics.ikine import pose_error
from kinematics.jacobian import jacobian
from kinematics.limits import JOINT_LIMITS, LIMITED, VELOCITY_LIMITS
from kinematics.manipulability import manipulability

K_GAIN = 5.0         # 1/s: the error halves every ln(2)/5 = 0.14 s
LAMBDA_MAX = 0.1     # DLS: largest damping, reached at sigma_min = 0
EPSILON = 0.05       # DLS: damping starts when sigma_min goes below this
LIMIT_MARGIN = 0.03  # rad: distance to a joint limit where the joint is stopped

TEXT_EVERY = 25      # simulator steps between two updates of the text on the screen (50 ms)
START_DELAY = 5.0    # s: the robot waits before the first motion, to frame the scene for the video
BETWEEN_RUNS = 2.0   # s: pause between two runs of the same scenario


class ViewerClosed(Exception):
    """Raised when the viewer window is closed."""


def damping(sigma_min):
    """lambda^2 of the DLS: 0 far from singularities, growing smoothly up to LAMBDA_MAX^2 at sigma_min = 0."""
    if sigma_min >= EPSILON:
        return 0.0
    return LAMBDA_MAX**2 * (1 - (sigma_min / EPSILON) ** 2)


def resolved_rate(J, v, method="pinv"):
    """Joint velocities for the tool velocity v (6 values), with the pseudoinverse or the DLS."""
    if method == "pinv":
        return np.linalg.pinv(J) @ v
    lambda2 = damping(manipulability(J)[2])
    return J.T @ np.linalg.solve(J @ J.T + lambda2 * np.eye(6), v)


def tracking_command(q, T_d, v_d, method="pinv"):
    """q_dot = J^+ (v_d + K e): follow the reference pose T_d moving at v_d."""
    e = pose_error(T_d, fkine(q))
    return resolved_rate(jacobian(q), v_d + K_GAIN * e, method)


def limit_velocities(q, q_dot):
    """Apply the joint limits to q_dot. Returns (q_dot, scale, stopped).

    scale: factor applied to respect the speed limits (1 = nothing changed).
    stopped: True for each joint stopped at a position limit.
    """
    q_dot = q_dot.copy()
    stopped = np.zeros(7, dtype=bool)
    for i in LIMITED:
        lower, upper = JOINT_LIMITS[i]
        if (q[i] > upper - LIMIT_MARGIN and q_dot[i] > 0) or (q[i] < lower + LIMIT_MARGIN and q_dot[i] < 0):
            q_dot[i] = 0.0
            stopped[i] = True
    ratio = np.max(np.abs(q_dot) / VELOCITY_LIMITS)
    scale = 1.0 / ratio if ratio > 1 else 1.0
    return q_dot * scale, scale, stopped


def run(model, data, reference, controller, duration, viewer=None, label=""):
    """Run the control loop for `duration` seconds, one control cycle per simulator step.

    reference(t) -> (T_d, v_d): desired tool pose (4x4) and velocity (6 values) at time t,
    counted from the start of this call.
    With a viewer: real time, and the label and live measures written on the screen.
    controller(q, T_d, v_d) -> q_dot: joint velocities before the limits.
    Returns a dict of arrays with what was measured in the simulator, one row per step.
    """
    site = model.site("pinch_site").id
    velocity = np.zeros(6)
    clock = RealTime(data)
    log = {key: [] for key in ("t", "q", "q_dot", "q_dot_cmd", "q_dot_raw", "x_d", "x", "v_d", "v",
                               "pos_err", "rot_err", "w", "sigma_min", "scale", "stopped")}

    for step in range(int(duration / model.opt.timestep)):
        mujoco.mj_forward(model, data)  # tool pose and velocity for the current q (mj_step leaves the old ones)
        t = data.time - clock.sim_start  # time since the start of this motion
        q = data.qpos[:7].copy()                       # measured joint angles
        T_d, v_d = reference(t)
        q_dot_raw = controller(q, T_d, v_d)
        q_dot_cmd, scale, stopped = limit_velocities(q, q_dot_raw)
        data.ctrl[:7] = q_dot_cmd

        # measured in the simulator, at the current state
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_SITE, site, velocity, 0)
        x = data.site_xpos[site].copy()
        R = data.site_xmat[site].reshape(3, 3)
        cos_angle = np.clip((np.trace(R.T @ T_d[:3, :3]) - 1) / 2, -1.0, 1.0)
        w, _, sigma_min = manipulability(jacobian(q))
        for key, value in (("t", t), ("q", q), ("q_dot", data.qvel[:7].copy()), ("q_dot_cmd", q_dot_cmd),
                           ("q_dot_raw", q_dot_raw), ("x_d", T_d[:3, 3].copy()), ("x", x),
                           ("v_d", v_d[:3].copy()), ("v", velocity[3:].copy()),  # [angular, linear]
                           ("pos_err", np.linalg.norm(T_d[:3, 3] - x)),
                           ("rot_err", np.degrees(np.arccos(cos_angle))),
                           ("w", w), ("sigma_min", sigma_min), ("scale", scale), ("stopped", stopped)):
            log[key].append(value)

        mujoco.mj_step(model, data)
        if viewer is not None:
            if step % TEXT_EVERY == 0:
                show_text(viewer, "run\ntime\nw\nsigma_min\ntool error\ntool speed",
                          f"{label}\n{t:.2f} s\n{w:.4f}\n{sigma_min:.4f}\n"
                          f"{log['pos_err'][-1] * 1000:.1f} mm\n{np.linalg.norm(velocity[3:]):.3f} m/s")
            clock.sync(viewer)

    return {key: np.array(values) for key, values in log.items()}



class RealTime:
    """Keeps the simulation at the pace of the wall clock while the viewer is open."""

    def __init__(self, data):
        self.data = data
        self.wall_start = time.perf_counter()
        self.sim_start = data.time

    def sync(self, viewer):
        if not viewer.is_running():
            raise ViewerClosed
        viewer.sync()
        # sleep only what is left after the computation of this cycle
        ahead = (self.data.time - self.sim_start) - (time.perf_counter() - self.wall_start)
        if ahead > 0:
            time.sleep(ahead)


def show_text(viewer, labels, values):
    """Two columns of text in the top left corner of the viewer."""
    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, labels, values))


def wait(model, data, viewer, seconds, message):
    """Hold still (zero joint velocity) for some seconds, with a message and a countdown on the screen."""
    data.ctrl[:7] = 0.0
    clock = RealTime(data)
    steps = int(seconds / model.opt.timestep)
    for step in range(steps):
        if step % TEXT_EVERY == 0:
            show_text(viewer, "next\nstarts in", f"{message}\n{(steps - step) * model.opt.timestep:.0f} s")
        mujoco.mj_step(model, data)
        clock.sync(viewer)


def hold_until_closed(model, data, viewer, message="done"):
    """Command zero joint velocity and keep the simulation running until the window is closed."""
    data.ctrl[:7] = 0.0
    show_text(viewer, "status", f"{message} (close the window to exit)")
    clock = RealTime(data)
    while viewer.is_running():
        mujoco.mj_step(model, data)
        clock.sync(viewer)
