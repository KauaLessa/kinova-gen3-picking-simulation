"""Diagnosis of the joint_1 lock: does base_link/shoulder_link contact block the joint?

Commands joint_1 to 1.0 rad and prints, over time, the joint angle, the motor force and the number
of contacts. If base_link and shoulder_link touch, the force of that contact is printed too.
It runs twice: with the scene as it is, and with the collisions of base_link and shoulder_link disabled.

The scenes already have a <contact><exclude> for this pair, so today both runs move freely.
To see the original problem, remove that <exclude> from simulation/shelf_scene.xml first: the first run
then shows joint_1 stuck near 0 and a contact force of about 1.8e6 N, and the second run moves freely.

Usage:
    python helpers/j1_diag.py
"""
from pathlib import Path

import mujoco
import numpy as np

SCENE = Path(__file__).resolve().parents[1] / "simulation" / "shelf_scene.xml"
START = np.array([0, 0.26179939, 0, 2.26892803, 0, -0.95993109, 0.0])


def run(label, disable_base_shoulder=False):
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    if disable_base_shoulder:
        for g in range(model.ngeom):
            if model.body(model.geom_bodyid[g]).name in ("base_link", "shoulder_link"):
                model.geom_contype[g] = 0
                model.geom_conaffinity[g] = 0
    data.qpos[:7] = START
    data.ctrl[:7] = START
    mujoco.mj_forward(model, data)
    for _ in range(500):  # let the arm settle
        mujoco.mj_step(model, data)
    data.ctrl[0] = 1.0  # ask joint_1 to turn
    print(label)
    for k in range(1500):
        mujoco.mj_step(model, data)
        if k % 300 == 299:
            print("  t=%.1fs  q1=%.3f  ctrl1=%.2f  actuator force=%.1f  ncon=%d" %
                  (data.time, data.qpos[0], data.ctrl[0], data.actuator_force[0], data.ncon))
    force = np.zeros(6)
    for i in range(data.ncon):
        c = data.contact[i]
        names = (model.body(model.geom_bodyid[c.geom1]).name, model.body(model.geom_bodyid[c.geom2]).name)
        if "base_link" in names and "shoulder_link" in names:
            mujoco.mj_contactForce(model, data, i, force)
            print("  base-shoulder contact: dist=%.4f normal force=%.1f" % (c.dist, force[0]))
            break


run("scene as it is")
run("base_link and shoulder_link collisions disabled", True)
