"""Collision data from an early stage of the project, when the start pose was HOME.

Part 1: the joint-by-joint sequence HOME -> joint_4 -> joint_2 -> joint_6 -> APPROACH.
Part 2: each joint swept alone from HOME to its lower limit, to its upper limit and back.
        The continuous joints (1, 3, 5, 7) are swept by +-CONTINUOUS_SWEEP.

For every segment it reports the closest distance to the obstacles, the contacts, whether the
joint really followed the command (a blocked joint shows a large tracking error) and whether
any box was pushed.

HOME is no longer the start pose of main.py (that is REST now), so this script does not check the
final motion. It was how the joint_1 lock was first noticed: with the scene as it was then, joint_1
showed a large tracking error. The scenes now exclude the base_link/shoulder_link contact, so the
lock no longer appears (see j1_diag.py).

Usage:
    python helpers/sweep_joints.py
"""
from pathlib import Path

import mujoco
import numpy as np

SCENE = Path(__file__).resolve().parents[1] / "simulation" / "shelf_scene.xml"

HOME = np.array([0, 0.26179939, 0, 2.26892803, 0, -0.95993109, 0.0])
APPROACH = np.array([0, 0.27, 0, 2.01, 0, -0.714, 0.0])
CONTINUOUS_SWEEP = np.pi  # half-range used for the joints that have no limit (rad)
SEGMENT_TIME = 3.0
DISTMAX = 0.30
SAMPLE_EVERY = 20
KNOWN_SELF_CONTACT = ("base_link", "shoulder_link")  # the contact behind the joint_1 lock, see j1_diag.py

model = mujoco.MjModel.from_xml_path(str(SCENE))
data = mujoco.MjData(model)
base = model.body("base_link").id
robot_geoms = [g for g in range(model.ngeom)
               if model.body_rootid[model.geom_bodyid[g]] == base and model.geom_group[g] == 3]
obstacle_geoms = [g for g in range(model.ngeom) if model.body_rootid[model.geom_bodyid[g]] != base]
base_geoms = {g for g in robot_geoms if model.geom_bodyid[g] == base}
BOXES = ("box_low", "box_mid", "box_high")


def clearance():
    best, pair, fromto = DISTMAX, None, np.zeros(6)
    for g1 in robot_geoms:
        for g2 in obstacle_geoms:
            if g1 in base_geoms and model.geom_bodyid[g2] == 0:
                continue  # the base always rests on the floor
            d = mujoco.mj_geomDistance(model, data, g1, g2, DISTMAX, fromto)
            if d < best:
                other = model.body(model.geom_bodyid[g2]).name if model.geom_bodyid[g2] else "floor"
                best, pair = d, (model.body(model.geom_bodyid[g1]).name, other)
    return best, pair


def contacts():
    other, own = set(), set()
    for c in data.contact[:data.ncon]:
        b1, b2 = model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2]
        in1, in2 = model.body_rootid[b1] == base, model.body_rootid[b2] == base
        pair = (model.body(b1).name, model.body(b2).name)
        if in1 != in2:
            other.add(pair)
        elif in1 and in2 and pair != KNOWN_SELF_CONTACT:
            own.add(pair)
    return other, own


def start_at(q):
    mujoco.mj_resetData(model, data)
    data.qpos[:7] = q
    data.ctrl[:7] = q
    mujoco.mj_forward(model, data)
    for _ in range(int(1.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)


def run_segment(q_to):
    """Move linearly in joint space from the current command to q_to, with the physics on."""
    q_from = data.ctrl[:7].copy()
    steps = int(SEGMENT_TIME / model.opt.timestep)
    stats = {"clear": DISTMAX, "pair": None, "other": set(), "own": set(), "track": 0.0}
    for k in range(steps):
        s = (k + 1) / steps
        data.ctrl[:7] = q_from + s * (q_to - q_from)
        mujoco.mj_step(model, data)
        if k % SAMPLE_EVERY == 0 or k == steps - 1:
            mujoco.mj_forward(model, data)
            dist, pair = clearance()
            if dist < stats["clear"]:
                stats["clear"], stats["pair"] = dist, pair
            other, own = contacts()
            stats["other"] |= other
            stats["own"] |= own
            stats["track"] = max(stats["track"], float(np.abs(data.ctrl[:7] - data.qpos[:7]).max()))
    return stats


def boxes_moved(before):
    return max(float(np.linalg.norm(data.body(n).xpos - before[n])) for n in BOXES) * 100


def show(label, st):
    flag = "CONTACT" if st["other"] or st["own"] else "ok"
    print(f"  {label:<34} clearance {st['clear'] * 100:5.1f} cm {str(st['pair']) if st['pair'] else '':<34}"
          f" tracking error {st['track']:.2f} rad  [{flag}]")
    if st["other"] or st["own"]:
        print(f"      contacts: {sorted(st['other'] | st['own'])}")


# ---- Part 1: the user's joint-by-joint sequence
print("Part 1: sequence joint_4 -> joint_2 -> joint_6 (from HOME)")
start_at(HOME)
before = {n: data.body(n).xpos.copy() for n in BOXES}
q = HOME.copy()
for index, name in ((3, "joint_4"), (1, "joint_2"), (5, "joint_6")):
    q[index] = APPROACH[index]
    show(f"{name} -> {q[index]:+.3f}", run_segment(q))
pinch = data.site("pinch_site").xpos
print(f"  final pinch site {np.round(pinch, 3)} | gap to the box face {(0.63 - pinch[0]) * 100:.1f} cm"
      f" | boxes moved {boxes_moved(before):.2f} cm")

# ---- Part 2: every joint alone, over its whole range
print("\nPart 2: each joint alone from HOME: lower end, upper end, back to HOME")
for i in range(7):
    name = f"joint_{i + 1}"
    limited = bool(model.jnt_limited[model.joint(name).id])
    lo, hi = model.joint(name).range if limited else (HOME[i] - CONTINUOUS_SWEEP, HOME[i] + CONTINUOUS_SWEEP)
    start_at(HOME)
    before = {n: data.body(n).xpos.copy() for n in BOXES}
    print(f"{name} ({'limited' if limited else 'continuous, swept by +-%.2f rad around HOME' % CONTINUOUS_SWEEP}): "
          f"{lo:+.2f} .. {hi:+.2f} rad")
    for label, target in (("lower end", lo), ("upper end", hi), ("back to HOME", HOME[i])):
        q = HOME.copy()
        q[i] = target
        show(f"{label} ({target:+.2f})", run_segment(q))
    print(f"  boxes moved at most {boxes_moved(before):.2f} cm")
