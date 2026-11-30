"""Scenario 1: straight line of the tool at controlled speed, away from singularities.

Warehouse shelf scene, joints driven by velocity commands. The tool starts at APPROACH (in front of
the blue box, pointing at the shelf) and moves 30 cm sideways (+y), parallel to the shelf, with a
trapezoidal speed profile (0.1 m/s, 0.2 m/s^2). The orientation is kept constant.
Controller: q_dot = J^+ (v_d + K e), pseudoinverse.

Usage, from kinova-gen3-picking/:
    python -m scenarios.scenario1_line              (with the viewer)
    python -m scenarios.scenario1_line --no-viewer  (only the figure and the CSV)
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402
from scenarios.controller import (START_DELAY, ViewerClosed, hold_until_closed, run,  # noqa: E402
                                  tracking_command, wait)
from scenarios.plots import save_csv, three_panel_figure  # noqa: E402
from scenarios.trajectory import Trapezoid  # noqa: E402
from simulation.velocity_model import load_velocity_model  # noqa: E402

SCENE = ROOT / "simulation" / "shelf_scene.xml"
FIGURES = ROOT / "figures"

APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])  # same pose as src/main.py
DIRECTION = np.array([0.0, 1.0, 0.0])  # +y: sideways, parallel to the shelf
PROFILE = Trapezoid(length=0.30, v_max=0.10, acceleration=0.20)
SETTLE = 1.0  # s: time held at the end of the line

T_START = fkine(APPROACH)


def reference(t):
    """Desired tool pose and velocity at time t: a point moving along the line, same orientation."""
    s, s_dot = PROFILE(t)
    T_d = T_START.copy()
    T_d[:3, 3] += s * DIRECTION
    return T_d, np.concatenate([s_dot * DIRECTION, np.zeros(3)])


def controller(q, T_d, v_d):
    return tracking_command(q, T_d, v_d, method="pinv")


def report(log):
    v = np.linalg.norm(log["v"], axis=1)
    print(f"line of {PROFILE.length} m in {PROFILE.duration:.1f} s, peak speed {PROFILE.v_max} m/s")
    print(f"  max position error:    {log['pos_err'].max() * 1000:.2f} mm (final {log['pos_err'][-1] * 1000:.2f} mm)")
    print(f"  max orientation error: {log['rot_err'].max():.3f} deg")
    print(f"  max tool speed measured: {v.max():.3f} m/s")
    print(f"  max joint speed: {np.abs(log['q_dot']).max():.2f} rad/s; speed saturation: "
          f"{'yes' if (log['scale'] < 1).any() else 'no'}; joints stopped at a limit: "
          f"{'yes' if log['stopped'].any() else 'no'}")
    print(f"  w between {log['w'].min():.4f} and {log['w'].max():.4f}")
    save_csv(log, FIGURES / "scenario1.csv")
    three_panel_figure([("pinv", log)], FIGURES / "scenario1.png",
                       "Scenario 1: straight line (30 cm, +y) with trapezoidal speed, pseudoinverse")
    print("  saved figures/scenario1.csv and figures/scenario1.png")


def main():
    model = load_velocity_model(SCENE)
    data = mujoco.MjData(model)
    data.qpos[:7] = APPROACH
    mujoco.mj_forward(model, data)
    duration = PROFILE.duration + SETTLE

    if "--no-viewer" in sys.argv:
        report(run(model, data, reference, controller, duration))
        return
    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            wait(model, data, viewer, START_DELAY, "straight line, pseudoinverse")
            report(run(model, data, reference, controller, duration, viewer, label="straight line (pinv)"))
            hold_until_closed(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
