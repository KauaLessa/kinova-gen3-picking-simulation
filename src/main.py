"""Requirement 2: coordinated motion of the Kinova Gen3 in the warehouse shelf scene.

Several joints move at the same time. The robot starts folded and turned away from the shelf,
turns its base toward it and unfolds the arm until the hand is close to the blue box on the
middle shelf, and then folds back.
"""
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from common import JOINT_NAMES, ViewerClosed, hold, move_to, place_at, step

SCENE = Path(__file__).resolve().parents[1] / "simulation" / "shelf_scene.xml"

# Rest pose: the arm folded over its base (Kinova's "retract" pose) and turned 45 deg away from the shelf.
REST = np.radians([45, -20, 0, 146, 0, 50, 0])
# Hand ~11 cm from the front face of the blue box, tool horizontal (joint angles in radians).
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])

MOTION_TIME = 5.0  # s: duration of each coordinated motion


def gap_to_box(model, data):
    """Distance (m) from the pinch site to the front face of the blue box.

    Measured along x: the tool points along x and the front face of the box is a plane of constant x.
    """
    face_x = data.body("box_mid").xpos[0] - model.geom("box_mid_geom").size[0]
    return face_x - data.site("pinch_site").xpos[0]


def print_changes(start, end):
    """The joints that move in this motion, with their start and end angles."""
    for name, a, b in zip(JOINT_NAMES, start, end):
        if not np.isclose(a, b):
            print(f"  {name}: {np.degrees(a):+7.1f} deg -> {np.degrees(b):+7.1f} deg")


def show_on_screen(viewer, motion, gap):
    """Write the motion and the distance from the hand to the box in the corner of the viewer."""
    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                      "motion\nhand to blue box", f"{motion}\n{gap * 100:.1f} cm"))


def coordinated_motion(model, data, viewer):
    """Go from REST to APPROACH and back, with all the joints that change moving together."""
    hold(model, data, viewer, 2.0)  # a moment to see the scene
    for label, target in (("REST -> APPROACH", APPROACH), ("APPROACH -> REST", REST)):
        start = data.ctrl[:7].copy()
        print(f"\n{label}: these joints move at the same time")
        print_changes(start, target)
        show_on_screen(viewer, label, gap_to_box(model, data))

        move_to(model, data, viewer, target, MOTION_TIME)
        hold(model, data, viewer, 1.0)  # let the arm settle before reading the distance
        gap = gap_to_box(model, data)
        print(f"  distance from the hand to the front face of the blue box: {gap * 100:.1f} cm")
        show_on_screen(viewer, f"{label} (done)", gap)


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    place_at(model, data, REST)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            coordinated_motion(model, data, viewer)
            while True:  # keep the simulation running until the window is closed
                step(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
