"""Part B: several inverse kinematics solutions for the same tool pose, shown in the shelf scene.

The target is the pose of the tool in APPROACH (hand in front of the blue box, tool horizontal).
The arm has 7 joints for 6 pose coordinates, so this pose has many solutions. ikine returns
the one closest to its initial guess, so different guesses give different solutions:
  - APPROACH itself;
  - elbow swung left and right (joint_3 turned: the arm moves, the hand stays);
  - wrist flipped (joint_5 + pi, joint_6 negated, joint_7 + pi: same pose, other wrist).
The robot goes through them with move_to. Between two solutions the joints are interpolated,
so the hand leaves the target and comes back.
"""
import sys
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from common import ViewerClosed, hold, move_to, place_at, step

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # kinematics/ is in the project root, not in src/
from kinematics.fkine import fkine  # noqa: E402
from kinematics.ikine import ikine  # noqa: E402

SCENE = ROOT / "simulation" / "shelf_scene.xml"

# Same poses as src/main.py
REST = np.radians([45, -20, 0, 146, 0, 50, 0])
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])

# Initial guesses for ikine: each one leads to a different solution of the same pose.
GUESSES = [
    ("APPROACH", APPROACH),
    ("elbow left", APPROACH + [0, 0, 0.8, 0, 0, 0, 0]),
    ("elbow right", APPROACH + [0, 0, -0.8, 0, 0, 0, 0]),
    ("wrist flipped", APPROACH + [0, 0, 0, 0, np.pi, 2 * 0.714, np.pi]),
]


def solve_all(T_target):
    """(name, q) of each solution found by ikine. Stops the program if one is not found."""
    solutions = []
    for name, guess in GUESSES:
        q, ok, iterations = ikine(T_target, guess)
        if not ok:
            raise RuntimeError(f"ikine found no solution from the guess '{name}'")
        print(f"{name:<14} {iterations:>3} iterations  q (deg) = {np.round(np.degrees(q), 1)}")
        solutions.append((name, q))
    return solutions


def tool_error(data, T_target):
    """Distance (mm) and angle (deg) from the tool in the simulator to the target pose."""
    site = data.site("pinch_site")
    pos_err = np.linalg.norm(site.xpos - T_target[:3, 3]) * 1000
    R = site.xmat.reshape(3, 3).T @ T_target[:3, :3]
    return pos_err, np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)))


def show_on_screen(viewer, name, q, text):
    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                      "solution\njoints (deg)\ntool to target",
                      f"{name}\n{np.round(np.degrees(q)).astype(int)}\n{text}"))


def demo(model, data, viewer, T_target, solutions):
    hold(model, data, viewer, 2.0)  # a moment to see the scene
    for name, q in solutions:
        show_on_screen(viewer, name, q, "moving...")
        move_to(model, data, viewer, q)
        hold(model, data, viewer, 1.0)  # let the arm settle before measuring
        pos_err, rot_err = tool_error(data, T_target)
        print(f"{name:<14} tool to target in the simulator: {pos_err:.1f} mm, {rot_err:.2f} deg")
        show_on_screen(viewer, name, q, f"{pos_err:.1f} mm, {rot_err:.2f} deg")
        hold(model, data, viewer, 2.0)
    move_to(model, data, viewer, REST)


def main():
    T_target = fkine(APPROACH)
    print(f"target: tool at {np.round(T_target[:3, 3], 3)} m, pointing along x\n")
    solutions = solve_all(T_target)
    print()

    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    place_at(model, data, REST)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            demo(model, data, viewer, T_target, solutions)
            while True:  # keep the simulation running until the window is closed
                step(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
