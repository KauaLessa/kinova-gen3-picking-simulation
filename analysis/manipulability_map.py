"""Part C3: map of the manipulability w over two joints, joint_4 (elbow) and joint_6 (wrist).

The other joints are fixed at 0 (joint_2 = 0 included), so both singularities found in
analysis/singularities.py show up as lines where w = 0:
  - joint_4 = 0: arm stretched, boundary singularity;
  - joint_6 = 0: with joint_2 = 0 (and joint_3 = joint_5 = 0), internal singularity.

Usage, from kinova-gen3-picking/:
    python -m analysis.manipulability_map
"""
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.jacobian import jacobian  # noqa: E402
from kinematics.limits import JOINT_LIMITS  # noqa: E402
from kinematics.manipulability import manipulability  # noqa: E402

PNG_PATH = ROOT / "figures" / "w_map.png"

N = 101  # grid points per joint


def w_grid(q_fixed, i, j, n=N):
    """w over a grid of joints i and j (indices 0-6), the other joints as in q_fixed.

    Returns (values of joint i, values of joint j, W), with W[row j, column i].
    """
    qi = np.linspace(*JOINT_LIMITS[i], n)
    qj = np.linspace(*JOINT_LIMITS[j], n)
    W = np.zeros((n, n))
    for row, b in enumerate(qj):
        for col, a in enumerate(qi):
            q = q_fixed.copy()
            q[i], q[j] = a, b
            W[row, col] = manipulability(jacobian(q))[0]
    return qi, qj, W


def plot_map(ax, qi, qj, W):
    """Color map of w, with contour lines, on axes in degrees."""
    mesh = ax.pcolormesh(np.degrees(qi), np.degrees(qj), W, shading="auto", cmap="viridis")
    ax.contour(np.degrees(qi), np.degrees(qj), W, levels=8, colors="white", linewidths=0.5, alpha=0.6)
    return mesh


def main():
    qi, qj, W = w_grid(np.zeros(7), 3, 5)
    print(f"w over joint_4 x joint_6 ({N} x {N}): max {W.max():.4f}, median {np.median(W):.4f}")
    print(f"  mean w on joint_4 = 0: {W[:, N // 2].mean():.1e}   on joint_6 = 0: {W[N // 2, :].mean():.1e}")

    fig, ax = plt.subplots(figsize=(8, 6))
    mesh = plot_map(ax, qi, qj, W)
    fig.colorbar(mesh, ax=ax, label="manipulability w")
    ax.axvline(0, color="red", linestyle="--", linewidth=2,
               label="joint_4 = 0: arm stretched (boundary singularity)")
    ax.axhline(0, color="orange", linestyle="--", linewidth=2,
               label="joint_6 = 0 with joint_2 = 0: internal singularity")
    ax.set_xlabel("joint_4 (deg)")
    ax.set_ylabel("joint_6 (deg)")
    ax.set_title("Manipulability w over joint_4 and joint_6\n(joints 1, 2, 3, 5 and 7 at 0)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=1)
    fig.tight_layout()

    PNG_PATH.parent.mkdir(exist_ok=True)
    fig.savefig(PNG_PATH, dpi=150)
    print(f"saved {PNG_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
