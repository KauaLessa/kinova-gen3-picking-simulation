"""Requirement 2: the Kinova Gen3 in the warehouse shelf scene.

For now it opens the scene at HOME and keeps it there; the coordinated motion up to the
blue box is the next step.
"""
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from common import HOME, ViewerClosed, place_at, step

SCENE = Path(__file__).resolve().parents[1] / "scene" / "shelf_scene.xml"

# Hand ~11 cm from the front face of the blue box, tool horizontal (joint angles in radians).
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    place_at(model, data, HOME)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            while True:  # keep the simulation running until the window is closed
                step(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
