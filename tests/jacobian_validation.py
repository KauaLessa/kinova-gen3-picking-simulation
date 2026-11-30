"""Part C1: validation of the geometric jacobian against finite differences of fkine.

For each joint configuration, every column of J is compared with a numerical derivative:
moving joint i by +h and -h and looking at how the tool pose changes.
  linear part:  (p(q + h e_i) - p(q - h e_i)) / 2h
  angular part: the small rotation R(q + h e_i) R(q - h e_i)^T, divided by 2h
As an extra check, J is also compared with the jacobian MuJoCo computes for the pinch_site.

Usage, from kinova-gen3-picking/:
    python -m tests.jacobian_validation
"""
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import fkine  # noqa: E402
from kinematics.jacobian import jacobian  # noqa: E402

SCENE = ROOT / "simulation" / "scene.xml"

H = 1e-6           # rad: step of the finite differences
MAX_FD_DIFF = 1e-5

# Same poses as src/main.py
REST = np.radians([45, -20, 0, 146, 0, 50, 0])
APPROACH = np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])


def numerical_jacobian(q):
    """Jacobian (6x7) by central finite differences of fkine."""
    J = np.zeros((6, 7))
    for i in range(7):
        dq = np.zeros(7)
        dq[i] = H
        T_plus, T_minus = fkine(q + dq), fkine(q - dq)
        J[:3, i] = (T_plus[:3, 3] - T_minus[:3, 3]) / (2 * H)
        S = T_plus[:3, :3] @ T_minus[:3, :3].T  # ~ I + skew(w * 2H)
        J[3:, i] = np.array([S[2, 1] - S[1, 2], S[0, 2] - S[2, 0], S[1, 0] - S[0, 1]]) / 2 / (2 * H)
    return J


def mujoco_jacobian(model, data, q):
    """Jacobian (6x7) of the pinch_site computed by MuJoCo (also in the world/base frame)."""
    data.qpos[:7] = q
    mujoco.mj_forward(model, data)
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacp, jacr, model.site("pinch_site").id)
    return np.vstack([jacp[:, :7], jacr[:, :7]])


def main():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)

    rng = np.random.default_rng(0)  # fixed seed: the same configurations every run
    configs = [("zero", np.zeros(7)), ("REST", REST), ("APPROACH", APPROACH)]
    configs += [(f"random {k + 1}", rng.uniform(-np.pi, np.pi, 7)) for k in range(10)]

    print(f"{'configuration':<16}{'max |J - J_fd|':>16}{'max |J - J_mujoco|':>20}  result")
    worst_fd = worst_mj = 0.0
    for label, q in configs:
        J = jacobian(q)
        diff_fd = np.abs(J - numerical_jacobian(q)).max()
        diff_mj = np.abs(J - mujoco_jacobian(model, data, q)).max()
        worst_fd, worst_mj = max(worst_fd, diff_fd), max(worst_mj, diff_mj)
        print(f"{label:<16}{diff_fd:>16.2e}{diff_mj:>20.2e}  {'ok' if diff_fd < MAX_FD_DIFF else 'FAIL'}")

    print(f"\nworst difference to finite differences: {worst_fd:.2e} (criterion {MAX_FD_DIFF:.0e})")
    print(f"worst difference to MuJoCo: {worst_mj:.2e} "
          "(DH lengths rounded to 0.1 mm in the datasheet, as in Part A)")


if __name__ == "__main__":
    main()
