"""Part A: validation of fkine (classic DH) against the pose of the pinch_site read in MuJoCo.

For each joint configuration q, the tool pose is computed with fkine(q) and compared with the
pose MuJoCo computes for the same q. Position error in mm, orientation error in degrees (angle of
R_calc^T R_sim). Criterion: below 1 mm and 0.5 deg.

Usage, from kinova-gen3-picking/:
    python -m tests.fkine_validation
"""
import csv
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402

SCENE = ROOT / "simulation" / "scene.xml"
CSV_PATH = ROOT / "figures" / "fkine_validation.csv"

JOINT_NAMES = [f"joint_{i}" for i in range(1, 8)]
MAX_POS_ERR_MM = 1.0
MAX_ROT_ERR_DEG = 0.5

# Same poses as src/main.py
REST = np.radians([45, -20, 0, 146, 0, 50, 0])
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])


def joint_limits(model):
    """(lower, upper) of each joint: the model range for limited joints, -pi and pi for continuous ones."""
    limits = []
    for name in JOINT_NAMES:
        j = model.joint(name).id
        limits.append(tuple(model.jnt_range[j]) if model.jnt_limited[j] else (-np.pi, np.pi))
    return limits


def configurations(model):
    """(label, q) pairs: home poses, each joint at each limit, and random ones."""
    configs = [("zero (DH home)", np.zeros(7)), ("REST", REST), ("APPROACH", APPROACH)]

    limits = joint_limits(model)
    for i, (lower, upper) in enumerate(limits):
        for label, value in (("lower", lower), ("upper", upper)):
            q = np.zeros(7)
            q[i] = value
            configs.append((f"{JOINT_NAMES[i]} {label} ({value:+.2f})", q))

    rng = np.random.default_rng(0)  # fixed seed: the same random configurations every run
    lows, highs = np.array(limits).T
    for k in range(10):
        configs.append((f"random {k + 1}", rng.uniform(lows, highs)))
    return configs


def sim_pose(model, data, q):
    """Pose (4x4) of the pinch_site computed by MuJoCo for the joint angles q."""
    data.qpos[:7] = q
    mujoco.mj_forward(model, data)
    T = np.eye(4)
    T[:3, :3] = data.site("pinch_site").xmat.reshape(3, 3)
    T[:3, 3] = data.site("pinch_site").xpos
    return T


def errors(T_calc, T_sim):
    """Position error (mm) and orientation error (deg) between two poses."""
    pos_err = np.linalg.norm(T_calc[:3, 3] - T_sim[:3, 3]) * 1000
    R = T_calc[:3, :3].T @ T_sim[:3, :3]  # rotation that is left between the two
    cos_angle = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)  # clip: rounding can push it past 1
    return pos_err, np.degrees(np.arccos(cos_angle))


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)

    rows = []
    print(f"{'configuration':<28}{'pos err (mm)':>14}{'rot err (deg)':>15}  result")
    for label, q in configurations(model):
        pos_err, rot_err = errors(fkine(q), sim_pose(model, data, q))
        ok = pos_err < MAX_POS_ERR_MM and rot_err < MAX_ROT_ERR_DEG
        print(f"{label:<28}{pos_err:>14.3f}{rot_err:>15.4f}  {'ok' if ok else 'FAIL'}")
        rows.append([label, *np.round(q, 4), round(pos_err, 4), round(rot_err, 5), ok])

    max_pos = max(r[-3] for r in rows)
    max_rot = max(r[-2] for r in rows)
    passed = sum(r[-1] for r in rows)
    print(f"\nmax position error: {max_pos:.3f} mm  |  max orientation error: {max_rot:.4f} deg")
    print(f"{passed} of {len(rows)} configurations within {MAX_POS_ERR_MM} mm and {MAX_ROT_ERR_DEG} deg")

    CSV_PATH.parent.mkdir(exist_ok=True)
    with open(CSV_PATH, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["configuration", *[f"q{i} (rad)" for i in range(1, 8)],
                         "pos_err_mm", "rot_err_deg", "ok"])
        writer.writerows(rows)
    print(f"saved {CSV_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
