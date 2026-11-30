"""Part C2: a boundary singularity in the simulator, the arm stretched out horizontally.

The robot stands on the pedestal (free space around it). The arm starts bent and stretches:
joint_4 (elbow) and joint_6 (wrist) go to 0, with joint_2 at 90 deg, so the arm ends straight and
horizontal. On the screen, computed from the joint angles measured in the simulator:
  - w, sigma_min and kappa of the jacobian;
  - a red arrow at the tool, along the direction in which the tool moves the least for a unit
    joint velocity (the smallest singular value of the linear part of J).
When the arm is straight, that direction is along the arm: the tool cannot get any farther from
the shoulder, so no joint velocity moves it that way. It is a boundary singularity.
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from common import ViewerClosed, hold, move_to, place_at, step

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # kinematics/ is in the project root, not in src/
from kinematics.ikine import SHOULDER  # noqa: E402
from kinematics.jacobian import jacobian  # noqa: E402
from kinematics.manipulability import manipulability  # noqa: E402

SCENE = ROOT / "simulation" / "limits_scene.xml"

START = np.array([0.0, np.pi / 2, 0.0, -1.5, 0.0, -1.0, 0.0])  # arm bent, pointing along x
STRAIGHT = np.array([0.0, np.pi / 2, 0.0, 0.0, 0.0, 0.0, 0.0])  # arm straight and horizontal
MOTION_TIME = 6.0   # s
SEGMENTS = 60       # the motion is split so the screen is updated along the way
ARROW_LENGTH = 0.3  # m
ARROW_COLOR = np.array([1.0, 0.1, 0.1, 1.0], dtype=np.float32)


def weakest_direction(J, tool):
    """Unit vector of the tool direction with the smallest linear singular value, and that value.

    The sign of a singular vector is arbitrary: it is chosen to point away from the shoulder.
    """
    U, sigma, _ = np.linalg.svd(J[:3])  # linear part only: rows of the tool velocity in m/s
    direction = U[:, -1]
    if direction @ (tool - SHOULDER) < 0:
        direction = -direction
    return direction, sigma[-1]


def update_screen(viewer, data):
    """Measures from the current joint angles, as text and as the arrow at the tool."""
    q = data.qpos[:7].copy()
    J = jacobian(q)
    w, kappa, sigma_min = manipulability(J)
    tool = data.site("pinch_site").xpos.copy()
    direction, sigma_lin = weakest_direction(J, tool)

    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                      "joint_4, joint_6 (deg)\nw\nsigma_min\nkappa\nred arrow: weakest linear dir",
                      f"{np.degrees(q[3]):.0f}, {np.degrees(q[5]):.0f}\n{w:.2e}\n{sigma_min:.2e}\n"
                      f"{kappa:.3g}\nsigma = {sigma_lin:.3f} m/rad"))

    viewer.user_scn.ngeom = 0
    geom = viewer.user_scn.geoms[0]
    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                        ARROW_COLOR)
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, 0.01, tool, tool + ARROW_LENGTH * direction)
    viewer.user_scn.ngeom = 1
    return w, sigma_min


def demo(model, data, viewer):
    update_screen(viewer, data)
    hold(model, data, viewer, 2.0)
    for k in range(1, SEGMENTS + 1):
        target = START + (k / SEGMENTS) * (STRAIGHT - START)
        move_to(model, data, viewer, target, MOTION_TIME / SEGMENTS)
        w, sigma_min = update_screen(viewer, data)
        if k % 10 == 0:
            print(f"joint_4 = {np.degrees(data.qpos[3]):6.1f} deg  w = {w:.2e}  sigma_min = {sigma_min:.2e}")
    hold(model, data, viewer, 1.0)
    w, sigma_min = update_screen(viewer, data)
    print(f"stretched, settled: w = {w:.2e}  sigma_min = {sigma_min:.2e}")


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    place_at(model, data, START)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            demo(model, data, viewer)
            while True:  # keep the simulation running until the window is closed
                step(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
