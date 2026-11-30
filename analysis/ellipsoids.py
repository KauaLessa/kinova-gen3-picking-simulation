"""Part C3: velocity manipulability ellipsoids (linear part) in three configurations.

For joint velocities of unit norm (|q_dot| = 1 rad/s), the tool linear velocity v = J_v q_dot
fills an ellipsoid: its semi-axes have the lengths of the singular values of J_v (3x7) and the
directions of the columns of U. A round ellipsoid means the tool moves equally well in every
direction; a flat one means there is a direction it can hardly move in.

Usage, from kinova-gen3-picking/:
    python -m analysis.ellipsoids
"""
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))  # project root, so that kinematics/ etc. are found when run as a file
from kinematics.fkine import frames  # noqa: E402
from kinematics.jacobian import jacobian  # noqa: E402
from kinematics.manipulability import manipulability  # noqa: E402

PNG_PATH = ROOT / "figures" / "ellipsoids.png"

SCALE = 0.3  # m drawn per m/s of tool velocity, the same in the three panels

CONFIGS = [
    ("well conditioned (APPROACH)", np.array([0.0, 0.27, 0.0, 2.01, 0.0, -0.714, 0.0])),
    ("intermediate", np.array([0.0, 0.27, 0.0, 0.8, 0.0, -0.4, 0.0])),
    ("near singularity (arm and wrist almost straight)", np.array([0.0, 0.27, 0.0, 0.05, 0.0, 0.05, 0.0])),
]


def ellipsoid_points(center, U, sigma, n=30):
    """Surface (x, y, z grids) of the ellipsoid center + U diag(sigma) (unit sphere), scaled."""
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, n), np.linspace(0, np.pi, n))
    sphere = np.stack([np.cos(u) * np.sin(v), np.sin(u) * np.sin(v), np.cos(v)])  # 3 x n x n
    points = np.einsum("ij,jkl->ikl", U @ np.diag(SCALE * sigma), sphere)
    return [points[k] + center[k] for k in range(3)]


def draw(ax, title, q):
    T = frames(q)
    joints = np.array([np.zeros(3)] + [Ti[:3, 3] for Ti in T])  # base origin + the 8 frames
    tool = joints[-1]
    U, sigma, _ = np.linalg.svd(jacobian(q)[:3])
    w, kappa, _ = manipulability(jacobian(q))

    ax.plot(*joints.T, "-o", color="gray", markersize=3, linewidth=3, label="arm")
    ax.plot_surface(*ellipsoid_points(tool, U, sigma), color="tab:blue", alpha=0.35, linewidth=0)
    for k in range(3):  # semi-axes
        end = tool + SCALE * sigma[k] * U[:, k]
        ax.plot(*np.array([tool, end]).T, color="tab:red", linewidth=1.5)

    ax.set_title(f"{title}\nsigma(J_v) = {np.round(sigma, 3)} m/rad\nw = {w:.2e}, kappa = {kappa:.3g}",
                 fontsize=9)
    ax.set_xlim(-0.5, 1.0)
    ax.set_ylim(-0.75, 0.75)
    ax.set_zlim(0.0, 1.5)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.view_init(elev=20, azim=-60)
    return sigma


def main():
    fig = plt.figure(figsize=(15, 6))
    for k, (title, q) in enumerate(CONFIGS):
        ax = fig.add_subplot(1, 3, k + 1, projection="3d")
        sigma = draw(ax, title, q)
        print(f"{title:<50} sigma(J_v) = {np.round(sigma, 4)}")
    fig.suptitle(f"Linear velocity manipulability ellipsoids at the tool (|q_dot| = 1 rad/s; "
                 f"drawn at {SCALE} m per m/s; red: semi-axes)")
    fig.tight_layout(rect=(0, 0, 1, 0.92))  # leave room on top for the main title

    PNG_PATH.parent.mkdir(exist_ok=True)
    fig.savefig(PNG_PATH, dpi=150)
    print(f"saved {PNG_PATH.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
