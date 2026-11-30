"""CSV logging and the three-panel figure of the scenarios (shared time axis, stacked panels).

1. joints: q_i(t) and q_dot_i(t), with the joint limits dashed;
2. tool: desired vs measured position, |v| desired vs measured, tracking error |e(t)| in position
   (mm) and orientation (deg);
3. manipulability: w(t) and sigma_min(t).
Critical instants (a dip of w, first speed saturation) are marked with vertical lines on every plot.
Optionally, a close-up of q_dot in a short time window is added at the bottom.
Everything plotted was measured in the simulator, except the desired values.
"""
import csv

import matplotlib.pyplot as plt
import numpy as np

from kinematics.limits import JOINT_LIMITS, LIMITED, VELOCITY_LIMITS

JOINT_COLORS = plt.cm.tab10(np.arange(7))
RUN_COLORS = ["tab:blue", "tab:orange", "tab:green"]


def save_csv(log, path):
    """One row per simulator step with everything that was logged."""
    columns = (["t"] + [f"q{i}" for i in range(1, 8)] + [f"q_dot{i}" for i in range(1, 8)]
               + [f"q_dot_cmd{i}" for i in range(1, 8)] + ["x_d", "y_d", "z_d", "x", "y", "z"]
               + ["vx_d", "vy_d", "vz_d", "vx", "vy", "vz"]
               + ["pos_err_m", "rot_err_deg", "w", "sigma_min", "speed_scale"])
    rows = np.column_stack([log["t"], log["q"], log["q_dot"], log["q_dot_cmd"], log["x_d"], log["x"],
                            log["v_d"], log["v"], log["pos_err"], log["rot_err"], log["w"],
                            log["sigma_min"], log["scale"]])
    path.parent.mkdir(exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(columns)
        writer.writerows(np.round(rows, 6))


def critical_instants(log):
    """(time, label) of the smallest w and of the first speed saturation, when they happen.

    The smallest w is only marked when w really dips during the motion (below 90 % of both its
    start and end values); when w is almost constant, its minimum is just noise.
    """
    w = log["w"]
    instants = []
    if w.min() < 0.9 * min(w[0], w[-1]):
        instants.append((log["t"][np.argmin(w)], "min w"))
    saturated = np.flatnonzero(log["scale"] < 1)
    if saturated.size:
        instants.append((log["t"][saturated[0]], "speed saturation"))
    return instants


def joint_plots(ax_q, ax_qd, log, label):
    for i in range(7):
        ax_q.plot(log["t"], log["q"][:, i], color=JOINT_COLORS[i], label=f"q{i + 1}")
        ax_qd.plot(log["t"], log["q_dot"][:, i], color=JOINT_COLORS[i], label=f"q{i + 1}")
    for i in LIMITED:  # joints 2, 4 and 6 have position limits
        for limit in JOINT_LIMITS[i]:
            ax_q.axhline(limit, color=JOINT_COLORS[i], linestyle="--", linewidth=0.8)
    for limit, style in ((VELOCITY_LIMITS[0], "--"), (VELOCITY_LIMITS[4], ":")):
        for sign in (1, -1):
            ax_qd.axhline(sign * limit, color="black", linestyle=style, linewidth=0.8)
    ax_q.set_ylabel(f"{label}\nq (rad)")
    ax_qd.set_ylabel(f"{label}\nq_dot (rad/s)")
    ax_q.set_title(f"1. Joints ({label}): limits of joints 2, 4, 6 dashed in their color; "
                   "speed limits 1.39 (--) and 1.22 (:) rad/s", fontsize=9, loc="left")


def zoom_plots(fig, grid_row, runs, zoom):
    """A close-up of the measured q_dot in the time window `zoom`, one plot per run, same scale.

    Every sample (one per 2 ms step) is drawn as a dot, so a command that flips sign at each step
    shows up as a zigzag instead of a solid block of color.
    """
    t0, t1 = zoom
    axes = []
    for k, (label, log) in enumerate(runs):
        ax = fig.add_subplot(grid_row[k], sharey=axes[0] if axes else None)
        inside = (log["t"] >= t0) & (log["t"] <= t1)
        for i in range(7):
            ax.plot(log["t"][inside], log["q_dot"][inside, i], ".-", color=JOINT_COLORS[i], markersize=3,
                    linewidth=0.8, label=f"q{i + 1}")
        for limit in (VELOCITY_LIMITS[0], -VELOCITY_LIMITS[0]):
            ax.axhline(limit, color="black", linestyle="--", linewidth=0.8)
        ax.set_title(f"Close-up {t0:.2f}-{t1:.2f} s ({label}): measured q_dot, one dot per 2 ms step",
                     fontsize=9, loc="left")
        ax.set_xlabel("time (s)")
        ax.grid(alpha=0.3)
        axes.append(ax)
    axes[0].set_ylabel("q_dot (rad/s)")
    return axes


def three_panel_figure(runs, path, title, zoom=None):
    """runs: list of (label, log). Several runs are overlaid on the tool and manipulability plots.

    zoom: optional (t0, t1); adds a close-up of q_dot in that window at the bottom, one plot per run.
    """
    n = len(runs)
    rows = 2 * n + 5
    fig = plt.figure(figsize=(11, 3 + 2.1 * (rows + (1 if zoom else 0))))
    grid = fig.add_gridspec(rows + (1 if zoom else 0), n)
    axes = [fig.add_subplot(grid[0, :])]
    axes += [fig.add_subplot(grid[r, :], sharex=axes[0]) for r in range(1, rows)]  # shared time axis
    for ax in axes[:-1]:
        ax.tick_params(labelbottom=False)
    for k, (label, log) in enumerate(runs):
        joint_plots(axes[2 * k], axes[2 * k + 1], log, label)
    axes[0].legend(ncol=7, fontsize=7, loc="upper right")
    if n > 1:  # same scale on the joint plots of the compared runs
        for first in (0, 1):
            low = min(axes[2 * k + first].get_ylim()[0] for k in range(n))
            high = max(axes[2 * k + first].get_ylim()[1] for k in range(n))
            for k in range(n):
                axes[2 * k + first].set_ylim(low, high)
    ax_pos, ax_v, ax_e, ax_w, ax_s = axes[2 * n:]
    ax_rot = ax_e.twinx()  # orientation error, on its own scale at the right

    for k, (label, log) in enumerate(runs):
        color = RUN_COLORS[k]
        for c, (axis, style) in enumerate(zip("xyz", ("-", "--", ":"))):
            ax_pos.plot(log["t"], log["x"][:, c], color=color, linestyle=style, label=f"{axis} measured ({label})")
        ax_v.plot(log["t"], np.linalg.norm(log["v"], axis=1), color=color, label=f"measured ({label})")
        ax_e.plot(log["t"], log["pos_err"] * 1000, color=color, label=f"position ({label})")
        ax_rot.plot(log["t"], log["rot_err"], color=color, linestyle="--", label=f"orientation ({label})")
        ax_w.plot(log["t"], log["w"], color=color, label=label)
        ax_s.plot(log["t"], log["sigma_min"], color=color, label=label)
    reference = runs[0][1]
    for c, style in enumerate(("-", "--", ":")):
        ax_pos.plot(reference["t"], reference["x_d"][:, c], color="black", linestyle=style, linewidth=0.8,
                    label="desired" if c == 0 else None)
    ax_v.plot(reference["t"], np.linalg.norm(reference["v_d"], axis=1), color="black", linestyle="--",
              linewidth=1, label="desired")

    ax_pos.set_title("2. Tool: position x (-), y (--), z (:); desired in black", fontsize=9, loc="left")
    ax_pos.set_ylabel("position (m)")
    ax_v.set_ylabel("|v| (m/s)")
    ax_e.set_ylabel("position error (mm)")
    ax_rot.set_ylabel("orientation error (deg)")
    ax_e.set_title("tracking error: position (solid, left axis), orientation (dashed, right axis)",
                   fontsize=9, loc="left")
    ax_w.set_title("3. Manipulability", fontsize=9, loc="left")
    ax_w.set_ylabel("w")
    ax_s.set_ylabel("sigma_min")
    ax_s.set_xlabel("time (s)")
    for ax in (ax_pos, ax_v, ax_w, ax_s):
        ax.legend(fontsize=7, loc="upper right", ncol=2)
    lines = ax_e.get_lines() + ax_rot.get_lines()  # one legend for both axes of the error plot
    ax_e.legend(lines, [line.get_label() for line in lines], fontsize=7, loc="upper right", ncol=2)

    for k, (label, log) in enumerate(runs):  # critical instants on every plot
        for t, what in critical_instants(log):
            for ax in axes:
                ax.axvline(t, color=RUN_COLORS[k], linestyle="-." if what == "min w" else ":", linewidth=1)
            axes[0].annotate(f"{what} ({label})", (t, axes[0].get_ylim()[1]), fontsize=7, rotation=90,
                             va="top", ha="right", color=RUN_COLORS[k])
    for ax in axes:
        ax.grid(alpha=0.3)

    if zoom:
        for k in range(n):  # show where the close-up is, on the q_dot plots
            axes[2 * k + 1].axvspan(*zoom, color="gray", alpha=0.3)
        zoom_plots(fig, [grid[rows, k] for k in range(n)], runs, zoom)

    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0, 1, 0.985))  # leave room on top for the main title
    path.parent.mkdir(exist_ok=True)
    fig.savefig(path, dpi=130)
    plt.close(fig)
