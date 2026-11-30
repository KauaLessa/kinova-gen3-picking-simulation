"""Part C2: singular configurations of the Kinova Gen3, found with the SVD of the jacobian.

1. Candidate configurations (APPROACH with some joints set to 0): rank of J, sigma_min, w, kappa,
   the tool direction that is lost and the class (boundary or internal).
   The lost direction is the column of U for the smallest singular value: a tool velocity in that
   direction needs infinite joint velocity.
2. Random sampling: each condition is tested with the other joints random, to see whether it is
   singular for any arm pose or only together with other conditions.
   Exactly singular (rank 5) only with an extra condition (q3 = 0 here). Without it, sigma_min
   stays small but not zero: the small side offsets of the DH (d = 1.18 and 1.28 cm) keep the
   aligned axes parallel but apart. In practice these are near-singular too.

Usage, from kinova-gen3-picking/:
    python -m analysis.singularities
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import frames  # noqa: E402
from kinematics.ikine import SHOULDER  # noqa: E402
from kinematics.jacobian import jacobian  # noqa: E402
from kinematics.limits import JOINT_LIMITS  # noqa: E402
from kinematics.manipulability import manipulability  # noqa: E402

CSV_PATH = ROOT / "figures" / "singularities.csv"

RANK_TOL = 1e-9  # a singular value below this counts as zero
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])


def with_joints(q, **values):
    """Copy of q with some joints changed, e.g. with_joints(q, q4=0)."""
    q = q.copy()
    for name, value in values.items():
        q[int(name[1:]) - 1] = value
    return q


# (name, q, class): the class comes from the geometry, explained in the README
CANDIDATES = [
    ("APPROACH", APPROACH, "regular"),
    ("q6 = 0 (wrist axes 5, 7 aligned)", with_joints(APPROACH, q6=0), "regular"),
    ("q2 = 0 (shoulder axes 1, 3 aligned)", with_joints(APPROACH, q2=0), "regular"),
    ("q4 = 0 (arm stretched, q3 = 0)", with_joints(APPROACH, q4=0), "boundary"),
    ("q2 = 0 and q6 = 0 (q3 = q5 = 0)", with_joints(APPROACH, q2=0, q6=0), "internal"),
    ("q4 = 0 and q6 = 0", with_joints(APPROACH, q4=0, q6=0), "boundary (degenerate)"),
    ("zero pose (all aligned)", np.zeros(7), "boundary (degenerate)"),
]

# (name, joints fixed at 0) for the random sampling
CONDITIONS = [
    ("none (random)", {}),
    ("q6 = 0", {"q6": 0}),
    ("q2 = 0", {"q2": 0}),
    ("q4 = 0", {"q4": 0}),
    ("q4 = 0 and q3 = 0", {"q4": 0, "q3": 0}),
    ("q2 = 0 and q6 = 0", {"q2": 0, "q6": 0}),
    ("q2, q6 = 0 and q3 = 0", {"q2": 0, "q6": 0, "q3": 0}),
    ("q2, q6 = 0 and q5 = 0", {"q2": 0, "q6": 0, "q5": 0}),
]


def analyse(q):
    """Rank, sigma_min, w, kappa and the lost direction (linear, angular) of J(q)."""
    J = jacobian(q)
    U, sigma, _ = np.linalg.svd(J)
    w, kappa, sigma_min = manipulability(J)
    rank = int(np.sum(sigma > RANK_TOL))
    return rank, sigma_min, w, kappa, U[:3, -1], U[3:, -1]


def candidates_table():
    print("1. candidate configurations")
    print(f"{'configuration':<38}{'rank':>5}{'sigma_min':>11}{'w':>11}{'kappa':>10}"
          f"  {'lost linear dir':<24}{'lost angular dir':<24}class")
    rows = []
    for name, q, cls in CANDIDATES:
        rank, sigma_min, w, kappa, lin, ang = analyse(q)
        lost_lin = np.round(lin, 2) if rank < 6 else "-"
        lost_ang = np.round(ang, 2) if rank < 6 else "-"
        print(f"{name:<38}{rank:>5}{sigma_min:>11.2e}{w:>11.2e}{kappa:>10.3g}"
              f"  {str(lost_lin):<24}{str(lost_ang):<24}{cls}")
        rows.append([name, *np.round(q, 4), rank, sigma_min, w, kappa,
                     *np.round(lin, 4), *np.round(ang, 4), cls])

    # Check of the boundary singularity: the lost direction should point along the arm,
    # from the shoulder to the wrist (the tool cannot get farther away from the shoulder).
    q = with_joints(APPROACH, q4=0)
    wrist = frames(q)[5][:3, 3]  # origin of the frame of joint 6: the wrist center
    arm = (wrist - SHOULDER) / np.linalg.norm(wrist - SHOULDER)
    lin = analyse(q)[4]
    angle = np.degrees(np.arccos(abs(lin @ arm) / np.linalg.norm(lin)))
    print(f"\n   arm stretched: angle between the lost linear direction and the shoulder-wrist line: "
          f"{angle:.1f} deg")
    return rows


def sampling(n=500):
    print(f"\n2. random sampling: {n} configurations per condition, other joints random in the limits")
    print(f"{'condition':<22}{'min sigma_min':>15}{'median sigma_min':>18}{'rank < 6':>10}")
    rng = np.random.default_rng(0)
    for name, fixed in CONDITIONS:
        sigma_mins, singular = [], 0
        for _ in range(n):
            q = with_joints(rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1]), **fixed)
            rank, sigma_min = analyse(q)[:2]
            sigma_mins.append(sigma_min)
            singular += rank < 6
        print(f"{name:<22}{min(sigma_mins):>15.2e}{np.median(sigma_mins):>18.4f}{singular:>7} of {n}")


def main():
    rows = candidates_table()
    sampling()
    CSV_PATH.parent.mkdir(exist_ok=True)
    with open(CSV_PATH, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["configuration", *[f"q{i} (rad)" for i in range(1, 8)], "rank", "sigma_min",
                         "w", "kappa", "lost_vx", "lost_vy", "lost_vz", "lost_wx", "lost_wy", "lost_wz",
                         "class"])
        writer.writerows(rows)
    print(f"\nsaved {CSV_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
