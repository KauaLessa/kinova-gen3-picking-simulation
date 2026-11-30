"""Scenario 2: the tool reference crosses the boundary singularity (arm stretched), pinv vs DLS.

Pedestal scene (free space), joints driven by velocity commands. The tool points along +x at the
height of the shoulder and moves along +x, from x = 0.60 m to 10 mm BEYOND the reach of the arm
(arm and wrist straight, joint_4 = joint_6 = 0), waits 0.5 s and comes back, with a trapezoidal
speed profile (0.1 m/s, 0.2 m/s^2). The end of the path cannot be reached: near it J loses rank.

The same motion is run twice from the same start:
  - pseudoinverse: q_dot = J^+ (v_d + K e). Near the singularity J^+ has huge entries (1/sigma_min);
  - DLS: q_dot = J^T (J J^T + lambda^2 I)^-1 (v_d + K e), with
    lambda^2 = LAMBDA_MAX^2 (1 - (sigma_min / EPSILON)^2) when sigma_min < EPSILON, else 0.
    Far from the singularity lambda = 0 and DLS is the pseudoinverse; near it the damping keeps
    q_dot bounded (at most about |v| / (2 lambda)), at the cost of a tracking error.

Usage, from kinova-gen3-picking/:
    python -m scenarios.scenario2_singularity              (with the viewer: pinv, then DLS)
    python -m scenarios.scenario2_singularity --no-viewer  (only the figure and the CSVs)
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402
from kinematics.ikine import ikine  # noqa: E402
from scenarios.controller import (BETWEEN_RUNS, START_DELAY, ViewerClosed,  # noqa: E402
                                  hold_until_closed, run, tracking_command, wait)
from scenarios.plots import save_csv, three_panel_figure  # noqa: E402
from scenarios.trajectory import Trapezoid  # noqa: E402
from simulation.velocity_model import load_velocity_model  # noqa: E402

SCENE = ROOT / "simulation" / "limits_scene.xml"
FIGURES = ROOT / "figures"

STRETCHED = np.array([0.0, np.pi / 2, 0.0, 0.0, 0.0, 0.0, 0.0])  # arm and wrist straight, along +x
T_STRETCHED = fkine(STRETCHED)  # the farthest the tool can go along +x with this orientation
X_START = 0.60
OVERSHOOT = 0.010  # m: the path ends 10 mm beyond the reach
PROFILE = Trapezoid(length=T_STRETCHED[0, 3] + OVERSHOOT - X_START, v_max=0.10, acceleration=0.20)
WAIT = 0.5  # s at the far end
DURATION = 2 * PROFILE.duration + WAIT + 1.0
ZOOM = (3.80, 3.85)  # s: close-up window in the figure, inside the passage near the singularity

T_START = T_STRETCHED.copy()
T_START[0, 3] = X_START


def reference(t):
    """Out along +x, wait, and back."""
    if t < PROFILE.duration + WAIT:
        s, s_dot = PROFILE(t)
    else:
        s, s_dot = PROFILE(t - PROFILE.duration - WAIT)
        s, s_dot = PROFILE.length - s, -s_dot
    T_d = T_START.copy()
    T_d[0, 3] += s
    return T_d, np.array([s_dot, 0, 0, 0, 0, 0])


def start_configuration():
    """IK of the start pose, elbow up. (Elbow down puts joint_2 at 128 deg, right at its limit.)"""
    q, ok, _ = ikine(T_START, np.array([0.0, np.pi / 2, 0.0, 0.5, 0.0, 0.5, 0.0]))
    if not ok:
        raise RuntimeError("no IK solution for the start of the path")
    return q


def run_method(model, data, q_start, method, viewer=None, delay=0.0):
    """Put the robot at q_start and run the motion with the method "pinv" or "dls".

    With a viewer, the robot first waits `delay` seconds at the start, with the method on the screen.
    """
    data.qpos[:] = model.qpos0
    data.qpos[:7] = q_start
    data.qvel[:] = 0.0
    data.time = 0.0
    mujoco.mj_forward(model, data)
    label = {"pinv": "pseudoinverse", "dls": "DLS"}[method]
    if viewer is not None:
        wait(model, data, viewer, delay, label)
    return run(model, data, reference, lambda q, T_d, v_d: tracking_command(q, T_d, v_d, method),
               DURATION, viewer, label)


def report(logs):
    print(f"path: x from {X_START} m to {T_STRETCHED[0, 3] + OVERSHOOT:.4f} m "
          f"(reach {T_STRETCHED[0, 3]:.4f} m) and back, 0.1 m/s")
    print(f"{'method':<8}{'peak q_dot asked':>18}{'peak q_dot measured':>21}{'max |e| (mm)':>14}"
          f"{'final |e| (mm)':>16}{'min w':>10}{'saturated steps':>17}")
    for label, log in logs:
        print(f"{label:<8}{np.abs(log['q_dot_raw']).max():>18.4g}{np.abs(log['q_dot']).max():>21.2f}"
              f"{log['pos_err'].max() * 1000:>14.1f}{log['pos_err'][-1] * 1000:>16.2f}{log['w'].min():>10.1e}"
              f"{np.sum(log['scale'] < 1):>17}")
        save_csv(log, FIGURES / f"scenario2_{label.lower()}.csv")
    three_panel_figure(logs, FIGURES / "scenario2.png",
                       "Scenario 2: path 10 mm beyond the reach (boundary singularity), pseudoinverse vs DLS",
                       zoom=ZOOM)
    print("saved figures/scenario2_pinv.csv, figures/scenario2_dls.csv and figures/scenario2.png")


def main():
    model = load_velocity_model(SCENE)
    data = mujoco.MjData(model)
    q_start = start_configuration()

    if "--no-viewer" in sys.argv:
        report([(m, run_method(model, data, q_start, m.lower())) for m in ("pinv", "DLS")])
        return
    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            logs = []
            for method, delay in (("pinv", START_DELAY), ("DLS", BETWEEN_RUNS)):
                print(f"running {method}...")
                logs.append((method, run_method(model, data, q_start, method.lower(), viewer, delay)))
            report(logs)
            hold_until_closed(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
