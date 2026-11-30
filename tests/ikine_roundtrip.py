"""Part B: round-trip test of the inverse kinematics, fkine(ikine(T_i)) = T_i.

N random joint configurations q_i inside the limits give the poses T_i = fkine(q_i).
ikine solves each T_i from the guess q = 0, and the pose of the answer is compared with T_i.
The poses are compared, not the angles: the arm is redundant, so ikine may find another q
that puts the tool at the same pose, and that is a correct answer too.

The errors are measured here, independently of ikine, in the same units as Part A:
position in mm and orientation in degrees (angle of R_calc^T R_i). A case marked ok by ikine
must also be inside the tolerances measured here.

Usage, from kinova-gen3-picking/:
    python -m tests.ikine_roundtrip
"""
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402
from kinematics.ikine import SHOULDER, TOL_POS, TOL_ROT, dls, ikine  # noqa: E402
from kinematics.limits import JOINT_LIMITS  # noqa: E402

CSV_PATH = ROOT / "figures" / "ikine_roundtrip.csv"

N = 200
TOL_POS_MM = TOL_POS * 1000
TOL_ROT_DEG = np.degrees(TOL_ROT)


def errors(T_calc, T_target):
    """Position error (mm) and orientation error (deg) between two poses, as in Part A."""
    pos_err = np.linalg.norm(T_calc[:3, 3] - T_target[:3, 3]) * 1000
    R = T_calc[:3, :3].T @ T_target[:3, :3]
    cos_angle = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    return pos_err, np.degrees(np.arccos(cos_angle))


def round_trip():
    """Run the N cases, print the summary and save the CSV."""
    rng = np.random.default_rng(1)  # fixed seed: the same configurations every run
    rows = []
    for i in range(N):
        q_i = rng.uniform(JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        T_i = fkine(q_i)
        first_ok = dls(T_i, np.zeros(7))[1]  # first attempt only, without restarts
        q, ok, iterations = ikine(T_i, np.zeros(7))
        pos_err, rot_err = errors(fkine(q), T_i)
        rows.append([i + 1, *np.round(q_i, 4), ok, first_ok, iterations,
                     round(pos_err, 6), round(rot_err, 6)])

    ok_rows = [r for r in rows if r[8]]
    failed = [r for r in rows if not r[8]]
    lying = [r for r in ok_rows if not (r[11] < TOL_POS_MM and r[12] < TOL_ROT_DEG)]

    print(f"round trip, N = {N} random configurations inside the joint limits, guess q = 0")
    print(f"  success on the first attempt: {sum(r[9] for r in rows)} of {N}")
    print(f"  success with restarts:        {len(ok_rows)} of {N}")
    print(f"  mean iterations (ok cases):   {np.mean([r[10] for r in ok_rows]):.1f}")
    print(f"  max position error (ok):      {max(r[11] for r in ok_rows):.6f} mm  (tolerance {TOL_POS_MM} mm)")
    print(f"  max orientation error (ok):   {max(r[12] for r in ok_rows):.6f} deg (tolerance {TOL_ROT_DEG:.4f} deg)")
    print(f"  ok cases outside tolerance:   {len(lying)}")
    for r in failed:
        print(f"  failed: case {r[0]}, best attempt {r[11]:.2f} mm, {r[12]:.3f} deg")

    CSV_PATH.parent.mkdir(exist_ok=True)
    with open(CSV_PATH, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["case", *[f"q{j} (rad)" for j in range(1, 8)], "ok", "first_attempt_ok",
                         "iterations", "pos_err_mm", "rot_err_deg"])
        writer.writerows(rows)
    print(f"  saved {CSV_PATH.relative_to(ROOT)}")


def error_cases():
    """Poses that have no valid answer: ikine must say so (ok = False), not return a q silently."""
    print("\nerror cases (expected: ok = False)")

    T = np.eye(4)
    T[:3, 3] = [1.5, 0.0, 0.3]
    q, ok, iterations = ikine(T, np.zeros(7))
    print(f"  target 1.5 m away (out of reach):       ok = {ok}, iterations = {iterations}")

    T = np.eye(4)
    T[:3, 3] = SHOULDER + [0.92, 0.0, 0.0]
    q, ok, iterations = ikine(T, np.zeros(7))
    print(f"  target 0.92 m from the shoulder:         ok = {ok}, iterations = {iterations}")

    q_beyond = np.array([0.0, 0.5, 0.0, 2.8, 0.0, 0.5, 0.0])  # joint_4 at 2.8 rad, limit 2.57
    q, ok, iterations = ikine(fkine(q_beyond), np.zeros(7))
    pos_err, rot_err = errors(fkine(q), fkine(q_beyond))
    print(f"  pose of joint_4 = 2.8 rad (beyond limit): ok = {ok}, iterations = {iterations}, "
          f"best attempt {pos_err:.1f} mm, {rot_err:.2f} deg, joint_4 = {q[3]:.2f} rad")


if __name__ == "__main__":
    round_trip()
    error_cases()
