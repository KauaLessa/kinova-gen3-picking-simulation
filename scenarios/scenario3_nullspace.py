"""Scenario 3: the hand holds still in front of the blue box while the arm improves its manipulability.

Warehouse shelf scene, joints driven by velocity commands. The hand must stay at the pre-grasp pose
in front of the blue box (the tool pose of APPROACH). The arm has 7 joints for the 6 coordinates of
that pose, so it can move without moving the hand (self-motion). The robot starts in another IK
solution of the same pose, with the elbow turned (guess joint_3 = +1.2 rad), where w is lower.

    q_dot = J^+ (K e)  +  (I - J^+ J) k0 grad(w)
            hold the hand   move in the null space toward larger w
J (I - J^+ J) = 0: the second term is a joint velocity that produces no tool velocity. It only
exists at velocity level, which is why this needs velocity control.
grad(w) is computed by central finite differences (2 x 7 evaluations of w), every 10 control
cycles (50 Hz) so the loop keeps up with real time.

The motion is run twice from the same start: without the null-space term (k0 = 0, nothing should
move) and with it (k0 = 20).

Usage, from kinova-gen3-picking/:
    python -m scenarios.scenario3_nullspace              (with the viewer)
    python -m scenarios.scenario3_nullspace --no-viewer  (only the figure and the CSVs)
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402
from kinematics.ikine import ikine, pose_error  # noqa: E402
from kinematics.jacobian import jacobian  # noqa: E402
from kinematics.manipulability import manipulability  # noqa: E402
from scenarios.controller import (BETWEEN_RUNS, K_GAIN, START_DELAY, ViewerClosed,  # noqa: E402
                                  hold_until_closed, run, wait)
from scenarios.plots import save_csv, three_panel_figure  # noqa: E402
from simulation.velocity_model import load_velocity_model  # noqa: E402

SCENE = ROOT / "simulation" / "shelf_scene.xml"
FIGURES = ROOT / "figures"

APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])  # same pose as src/main.py
T_HAND = fkine(APPROACH)  # the hand pose to hold
K0 = 20.0                 # gain of the null-space term
GRADIENT_EVERY = 10       # control cycles between two computations of grad(w) (50 Hz)
DURATION = 8.0
H = 1e-5                  # rad: step of the finite differences


def reference(t):
    """The hand holds still: fixed pose, zero velocity."""
    return T_HAND, np.zeros(6)


def gradient_w(q):
    """grad(w) by central finite differences: how w changes when each joint moves a little."""
    g = np.zeros(7)
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = H
        g[i] = (manipulability(jacobian(q + dq))[0] - manipulability(jacobian(q - dq))[0]) / (2 * H)
    return g


def make_controller(k0):
    state = {"cycle": 0, "gradient": np.zeros(7)}

    def controller(q, T_d, v_d):
        J = jacobian(q)
        J_pinv = np.linalg.pinv(J)
        if state["cycle"] % GRADIENT_EVERY == 0:
            state["gradient"] = gradient_w(q)
        state["cycle"] += 1
        null_space = np.eye(7) - J_pinv @ J  # projects any joint velocity onto those that do not move the hand
        return J_pinv @ (v_d + K_GAIN * pose_error(T_d, fkine(q))) + null_space @ (k0 * state["gradient"])

    return controller


def start_configuration():
    q, ok, _ = ikine(T_HAND, APPROACH + np.array([0.0, 0.0, 1.2, 0.0, 0.0, 0.0, 0.0]))
    if not ok:
        raise RuntimeError("no IK solution for the hand pose")
    return q


def run_case(model, data, q_start, label, k0, viewer=None, delay=0.0):
    """Put the robot at q_start and hold the hand, with null-space gain k0.

    With a viewer, the robot first waits `delay` seconds at the start, with the label on the screen.
    """
    data.qpos[:] = model.qpos0
    data.qpos[:7] = q_start
    data.qvel[:] = 0.0
    data.time = 0.0
    mujoco.mj_forward(model, data)
    if viewer is not None:
        wait(model, data, viewer, delay, f"hand held, null space {label}")
    return run(model, data, reference, make_controller(k0), DURATION, viewer, f"null space {label}")


def report(logs):
    print(f"hand held at {np.round(T_HAND[:3, 3], 3)} m for {DURATION} s")
    for label, log in logs:
        moved = np.degrees(np.abs(log["q"][-1] - log["q"][0]))
        print(f"  {label:<16} w {log['w'][0]:.4f} -> {log['w'][-1]:.4f}   max hand error "
              f"{log['pos_err'].max() * 1000:.2f} mm, {log['rot_err'].max():.3f} deg   "
              f"largest joint motion {moved.max():.1f} deg")
        save_csv(log, FIGURES / f"scenario3_{label.split()[0]}.csv")
    three_panel_figure(logs, FIGURES / "scenario3.png",
                       "Scenario 3: hand held in front of the blue box, null-space motion to increase w")
    print("  saved figures/scenario3_without.csv, figures/scenario3_with.csv and figures/scenario3.png")


def main():
    model = load_velocity_model(SCENE)
    data = mujoco.MjData(model)
    q_start = start_configuration()
    cases = (("without (k0 = 0)", 0.0), ("with (k0 = 20)", K0))

    if "--no-viewer" in sys.argv:
        report([(label, run_case(model, data, q_start, label, k0)) for label, k0 in cases])
        return
    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            logs = []
            for (label, k0), delay in zip(cases, (START_DELAY, BETWEEN_RUNS)):
                print(f"running {label}...")
                logs.append((label, run_case(model, data, q_start, label, k0, viewer, delay)))
            report(logs)
            hold_until_closed(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
