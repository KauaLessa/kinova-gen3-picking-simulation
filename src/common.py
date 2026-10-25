"""Pieces shared by the two scripts: joint names and the basic motion helpers.

A pose is the seven joint angles in radians, in the order joint_1 ... joint_7.
"""
import time

import mujoco
import numpy as np

JOINT_NAMES = [f"joint_{i}" for i in range(1, 8)]

SPEED = 1.0         # rad/s: speed of the joint that moves the most in each motion
MIN_DURATION = 0.5  # s: shortest motion, so tiny moves are not instantaneous
PAUSE = 0.5         # s: time held at each end of a motion


class ViewerClosed(Exception):
    """Raised when the viewer window is closed, to stop whatever the program is doing."""


def place_at(model, data, pose):
    """Put the robot in `pose` right away.

    The first 7 entries of qpos are the robot joints (the boxes come after them);
    ctrl has one entry per actuator, so only the 7 robot joints.
    Writing both qpos and ctrl avoids a jerk: without ctrl the motors would pull toward 0.
    """
    data.qpos[:7] = pose
    data.ctrl[:7] = pose
    mujoco.mj_forward(model, data)


def step(model, data, viewer):
    """Advance the physics one step, update the image and keep the simulation in real time."""
    if not viewer.is_running():
        raise ViewerClosed
    mujoco.mj_step(model, data)
    viewer.sync()
    time.sleep(model.opt.timestep)


def hold(model, data, viewer, seconds):
    """Keep the current command for some seconds."""
    for _ in range(int(seconds / model.opt.timestep)):
        step(model, data, viewer)


def move_to(model, data, viewer, target, duration=None):
    """Move every joint at the same time, in a straight line in joint space, to target.

    Without `duration`, it is set by SPEED: the joint that moves the most goes at SPEED rad/s.
    """
    start = data.ctrl[:7].copy()
    if duration is None:
        duration = max(np.abs(target - start).max() / SPEED, MIN_DURATION)
    steps = int(duration / model.opt.timestep)
    for k in range(steps):
        s = (k + 1) / steps  # goes from 0 to 1
        data.ctrl[:7] = start + s * (target - start)
        step(model, data, viewer)
