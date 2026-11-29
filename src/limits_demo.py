"""Requirement 1: each joint of the Kinova Gen3 moves alone through its range.

The robot stands on a pedestal (simulation/limits_scene.xml), so every joint can reach its limits
without hitting the floor. The name and the limits of the joint are shown in the terminal
and in the corner of the viewer.
"""
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

from common import JOINT_NAMES, PAUSE, ViewerClosed, hold, move_to, place_at, step

SCENE = Path(__file__).resolve().parents[1] / "simulation" / "limits_scene.xml"

# Start pose of the demo: all joints at 0, the arm points straight up. The limits are symmetric
# around 0, and from this pose every joint reaches its limits without hitting anything.
START = np.zeros(7)
FULL_TURN = np.pi  # joints without limits: one full turn each way


def demo_range(model, name):
    """(lower, upper) angle in radians that the demo moves this joint through."""
    joint_id = model.joint(name).id
    if model.jnt_limited[joint_id]:
        return tuple(model.jnt_range[joint_id])
    return (-FULL_TURN, FULL_TURN)


def limits_text(model, name):
    """The limits of the joint as text (jnt_range is [0, 0] when the joint has no limits)."""
    joint_id = model.joint(name).id
    if not model.jnt_limited[joint_id]:
        return "continuous (no limits)"
    lo, hi = model.jnt_range[joint_id]
    return f"[{lo:+.2f}, {hi:+.2f}] rad = [{np.degrees(lo):+.0f}, {np.degrees(hi):+.0f}] deg"


def print_joint_table(model):
    """Name, limits of the robot and the range the demo uses, for each joint."""
    print(f"{'joint':<8} {'limits (rad)':<18} {'limits (deg)':<16} {'demo range (rad)':<18}")
    for name in JOINT_NAMES:
        joint_id = model.joint(name).id
        if model.jnt_limited[joint_id]:
            lo, hi = model.jnt_range[joint_id]
            limits_rad = f"[{lo:+.2f}, {hi:+.2f}]"
            limits_deg = f"[{np.degrees(lo):+.0f}, {np.degrees(hi):+.0f}]"
        else:
            limits_rad = limits_deg = "continuous"
        lo, hi = demo_range(model, name)
        print(f"{name:<8} {limits_rad:<18} {limits_deg:<16} [{lo:+.2f}, {hi:+.2f}]")


def show_on_screen(viewer, name, limits, demo):
    """Write the joint name, its limits and the demo range in the corner of the viewer."""
    viewer.set_texts((mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT,
                      "joint\nlimits\ndemo range", f"{name}\n{limits}\n{demo}"))


def move_each_joint(model, data, viewer):
    """Each joint alone goes from START to its lower end, to its upper end and back."""
    for index, name in enumerate(JOINT_NAMES):
        lower, upper = demo_range(model, name)
        limits = limits_text(model, name)
        demo = f"[{lower:+.2f}, {upper:+.2f}] rad"
        print(f"\n{name}: limits {limits}; demo range {demo}")
        show_on_screen(viewer, name, limits, demo)

        for label, angle in (("lower end", lower), ("upper end", upper), ("back to start", START[index])):
            target = START.copy()  # the other joints stay at 0
            target[index] = angle
            move_to(model, data, viewer, target)
            hold(model, data, viewer, PAUSE)
            print(f"  {label}: commanded {angle:+.2f} rad, reached {data.qpos[index]:+.2f} rad")


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    print_joint_table(model)
    place_at(model, data, START)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        try:
            hold(model, data, viewer, 2.0)  # a moment to see the scene
            move_each_joint(model, data, viewer)
            while True:  # keep the simulation running until the window is closed
                step(model, data, viewer)
        except ViewerClosed:
            pass


if __name__ == "__main__":
    main()
