"""The robot with velocity actuators and gravity compensation, built from the existing scenes.

The scene files are not changed: the scene is read with MjSpec and changed in memory.
  - each position actuator becomes a velocity actuator: torque = kv * (q_dot_command - q_dot),
    with the same gains as the model (kv = 100 for joints 1-4, 50 for joints 5-7);
  - ctrlrange = the joint speed limits of the datasheet, so a larger command is clipped;
  - gravity compensation on the arm links, applied through the actuators (actgravcomp).
Without it, a velocity actuator only pushes when there is a velocity error, and the arm
sinks under its own weight (231 mm in 3 s in a test).
"""
import mujoco

from kinematics.limits import VELOCITY_LIMITS

JOINT_NAMES = [f"joint_{i}" for i in range(1, 8)]
KV = [100, 100, 100, 100, 50, 50, 50]


def load_velocity_model(scene_xml):
    """MjModel of the scene in scene_xml with the robot driven by joint velocity commands."""
    spec = mujoco.MjSpec.from_file(str(scene_xml))
    for actuator in spec.actuators:
        i = JOINT_NAMES.index(actuator.name)
        actuator.set_to_velocity(kv=KV[i])
        actuator.ctrllimited = 1
        actuator.ctrlrange = [-VELOCITY_LIMITS[i], VELOCITY_LIMITS[i]]
    for body in spec.bodies:
        if body.name.endswith("_link"):  # the robot links (base_link ... bracelet_link)
            body.gravcomp = 1
    for joint in spec.joints:
        if joint.name in JOINT_NAMES:
            joint.actgravcomp = 1  # the compensation goes through the actuator (counts in its force)
    return spec.compile()
