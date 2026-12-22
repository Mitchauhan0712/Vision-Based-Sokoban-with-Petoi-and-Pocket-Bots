"""Makes the pictures in docs/figures from the recorded data and the CURRENT code.   Run from the project folder:  python docs/make_figures.py"""
import csv
import json
import math
import os
import sys

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
os.chdir(os.path.dirname(HERE))
import routeplan as R          # noqa: E402
import track as T              # noqa: E402

BLUE, ORANGE, AQUA, INK, GREY, LIGHT = "#257de0", "#f47230", "#00b894", "#191919", "#666666", "#dddddd"
OUT = os.path.join(HERE, "figures")
plt.rcParams.update({"font.size": 10, "font.family": "sans-serif", "text.color": INK, "axes.labelcolor": GREY, "axes.edgecolor": LIGHT,
                     "xtick.color": GREY, "ytick.color": GREY, "axes.spines.top": False, "axes.spines.right": False, "figure.dpi": 150})


def save(fig, name):
    fig.savefig(os.path.join(OUT, name), bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("wrote", name)


def rows(name):
    return list(csv.DictReader(open(os.path.join(HERE, "data", name))))


def scene():
    run = "runs/manual_20261219_153334/run.mp4"                       # the recording is 820 px high, the working picture was 845 px
    cap = cv2.VideoCapture(run)
    cap.set(1, 60)
    ok, im = cap.read()
    if not ok:
        return print("scene: recording not found, picture not made")
    cal, roi = T.Calibration.load(), [461, 0, 987, 644]
    z = T.auto_zoom(cal) * im.shape[0] / 845.0
    px = lambda p: (cv2.perspectiveTransform(np.float32(np.array(p) * 9.0).reshape(-1, 1, 2), np.linalg.inv(cal.H)).reshape(-1, 2) - np.array(roi[:2])) * z
    fig, ax = plt.subplots(figsize=(8.6, 5.6))
    ax.imshow(cv2.cvtColor(im, cv2.COLOR_BGR2RGB))
    P = px([[i, j] for i in range(5) for j in range(4)])
    ax.scatter(P[:, 0], P[:, 1], s=46, facecolors="none", edgecolors=ORANGE, linewidths=1.8, zorder=4)
    o, ex, ey = px([[0, 0], [4.55, 0], [0, 3.55]])
    for e, t in ((ex, "x"), (ey, "y")):
        ax.annotate("", e, o, arrowprops=dict(arrowstyle="-|>", color=ORANGE, lw=2.2))
        ax.text(e[0] + 14, e[1] + 4, t, color=ORANGE, fontsize=14, weight="bold")
    for (i, j) in ((0, 0), (4, 0), (0, 3), (4, 3)):
        q = px([[i, j]])[0]
        ax.text(q[0] + (12 if i else -12), q[1] - 14, f"({i},{j})", color="white", fontsize=9, ha="left" if i else "right",
                bbox=dict(boxstyle="round,pad=0.2", fc="#191919cc", ec="none"))
    ax.axis("off")
    save(fig, "01_scene_and_coordinates.png")


def perspective():
    fig, ax = plt.subplots(1, 3, figsize=(11.5, 3.9), gridspec_kw=dict(width_ratios=[1.15, 1, 1], wspace=0.32))
    a = ax[0]
    H, h, x = 10.0, 1.6, 5.0                                             # drawing only, not to scale
    a.plot([-0.5, 8], [0, 0], color=INK, lw=2)
    a.plot([0], [H], marker="s", ms=11, color=INK)
    a.text(0.35, H, "camera", va="center")
    xa = x * H / (H - h)
    a.plot([0, xa], [H, 0], color=ORANGE, lw=2)
    a.plot([x, x], [0, h], color=BLUE, lw=6, solid_capstyle="butt")
    a.plot([0, 0], [0, H], color=LIGHT, lw=1.2, ls="--")
    a.plot([x], [0], "o", color=BLUE, ms=9)
    a.plot([xa], [0], "o", color=ORANGE, ms=9)
    a.text(x - 0.35, h * 0.5, "marker on\nthe robot", ha="right", va="center")
    a.text(x, -0.55, "true", ha="center", va="top")
    a.text(xa + 0.1, -0.55, "seen", ha="left", va="top")
    a.text(0, -0.55, "G", ha="center", va="top", weight="bold")
    a.set(xlim=(-0.9, 8.2), ylim=(-1.7, H + 0.8), title="Why the marker is seen too far out\n(sketch, not to scale)")
    a.axis("off")
    L = [r for r in rows("landings.csv") if r["positions_already_corrected"] == "False"]
    for a, k, t, col in ((ax[1], "uncorrected", "Landing seen from the robot:\nbefore the correction", ORANGE), (ax[2], "corrected", "The same put-downs\nafter the correction", BLUE)):
        x, y = np.array([float(r[f"side_{k}"]) for r in L]), np.array([float(r[f"ahead_{k}"]) for r in L])
        a.axvline(0, color=LIGHT, lw=1)
        a.scatter(x, y, s=62, color=col, edgecolors="white", linewidths=1.5, zorder=3)
        a.set(xlim=(-0.45, 0.45), ylim=(1.85, 2.9), xlabel="sideways (cells, + = robot's right)", title=t)
        a.set_ylabel("ahead of the marker (cells)" if a is ax[1] else "")
        a.text(0.02, 0.97, f"n = {len(x)}\nmean {y.mean():.2f} ahead, {x.mean():+.2f} side\nsd {y.std():.2f} / {x.std():.2f}", transform=a.transAxes, va="top", fontsize=9, color=GREY)
        a.grid(color="#f0f0f0")
    save(fig, "02_perspective_correction.png")


def outline(ax, pose, held=False, color=INK, alpha=0.12, lw=1.4):
    x, y, h = pose
    c, s = math.cos(math.radians(h)), math.sin(math.radians(h))
    for x0, x1, w in R.rects(held):
        q = [(x + a * c - b * s, y + a * s + b * c) for a, b in ((x0, -w), (x1, -w), (x1, w), (x0, w))]
        ax.add_patch(Polygon(q, closed=True, fc=color, alpha=alpha, ec="none"))
        ax.add_patch(Polygon(q, closed=True, fc="none", ec=color, lw=lw))


def robot_frame():
    fig, ax = plt.subplots(figsize=(7.6, 4.1))
    outline(ax, (0, 0, 0))
    x0, x1, w = R.SKILL_BOX
    ax.add_patch(Rectangle((x0, -w), x1 - x0, 2 * w, fc="none", ec=GREY, ls="--", lw=1.2))
    ax.text(x1 + 0.04, w + 0.02, "space the grip and\nput-down need", fontsize=9, color=GREY, va="center")
    ax.plot(0, 0, "s", color=INK, ms=13)
    ax.text(0, 0.17, "marker centre\n= robot position", ha="center", va="top", fontsize=9)
    ax.add_patch(Circle((1.97, 0), R.CYL_R, fc=BLUE, alpha=0.35, ec=BLUE, lw=1.5))
    ax.plot(1.97, 0, "o", color=BLUE, ms=7)
    ax.plot(2.07, 0, "D", color=ORANGE, ms=7)
    ax.annotate("grip point 1.97", (1.97, 0), (1.62, -0.86), arrowprops=dict(arrowstyle="-", color=GREY), fontsize=10, ha="center")
    ax.annotate("put-down point 2.07", (2.07, 0), (2.75, -0.62), arrowprops=dict(arrowstyle="-", color=GREY), fontsize=10, ha="center")
    ax.annotate("", (0.62, -0.86), (0, -0.86), arrowprops=dict(arrowstyle="-|>", color=INK))
    ax.text(0.31, -0.91, "ahead (heading)", ha="center", fontsize=9)
    ax.annotate("", (-1.08, 0.6), (-1.08, 0), arrowprops=dict(arrowstyle="-|>", color=INK))
    ax.text(-1.13, 0.3, "side +\n(right)", ha="right", va="center", fontsize=9)
    ax.set(xlim=(-1.6, 3.35), ylim=(0.95, -1.08), aspect="equal", xlabel="grid cells (1 cell = 9 cm)")
    ax.set_yticks([])
    ax.spines["left"].set_visible(False)
    save(fig, "03_robot_frame.png")


def grips():
    G = rows("grips.csv")
    fig, ax = plt.subplots(2, 1, figsize=(7.6, 3.5), sharex=True, gridspec_kw=dict(hspace=0.55))
    rng = np.random.default_rng(1)
    for a, k, t in ((ax[0], "ahead_seen", "Distance as the camera showed it"), (ax[1], "ahead_corrected", "True distance (after the correction)")):
        for held, col, m, lab in ((True, BLUE, "o", "held"), (False, ORANGE, "X", "missed")):
            v = [float(g[k]) for g in G if (g["held"] == "True") == held]
            a.scatter(v, rng.uniform(-0.25, 0.25, len(v)), s=58, color=col, marker=m, edgecolors="white", linewidths=1, label=f"{lab} ({len(v)})", zorder=3)
        a.set(ylim=(-0.6, 0.6), xlim=(1.35, 2.3), yticks=[])
        a.set_title(t, loc="left", fontsize=10.5)
        a.spines["left"].set_visible(False)
        a.grid(axis="x", color="#f0f0f0")
    ax[0].legend(frameon=False, ncol=2, loc="upper left", fontsize=9)
    ax[1].set_xlabel("cylinder ahead of the robot's marker (cells)")
    save(fig, "04_grip_distance.png")


def route():
    """The table of 19 Dec 15:33, solved with the current planner; the route is the expected one, not a recording."""
    C = [(3.07, -0.09), (0.89, 2.93), (2.98, 1.99), (1.95, 1.95), (3.03, 2.96), (1.97, 0.94), (3.94, 2.98), (2.02, -0.06), (4.05, 2.04)]
    B, start, box = [(0.90, -0.13), (1.94, 2.94)], (-0.9, -0.05, 32.4), (-3.09, -1.99, 5.37, 3.18)
    f = "robots/robot1/moves_learned.json"
    mv = R.learned(R.MOVES, json.load(open(f)) if os.path.exists(f) else {})
    O = [(*q, R.CYL_R, R.MARGIN, "c") for q in C] + [(*q, R.BOT_R, R.MARGIN_BOT, "p") for q in B]
    F = R.MoveField(box, O, moves=mv)
    F.solve(R.facing(F.X, F.Y, F.H, C[0], 1.97, 0.0, O[1:], box, tol=16.0))
    V = F.V.reshape(F.H.shape).min(0)
    poses, p = [start], start
    for _ in range(25):
        if bool(R.facing(np.array([p[0]]), np.array([p[1]]), np.array([p[2]]), C[0], 1.97, 0.0, O[1:], box, tol=16.0)[0]):
            break
        name, _, _ = F.best(p)
        if name is None:
            break
        p = tuple(float(q) for q in R.after(p, *mv[name][2:5]))
        poses.append(p)
    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    from matplotlib.colors import LinearSegmentedColormap
    cm = LinearSegmentedColormap.from_list("b", ["#eaf3fe", "#9dc8f7", "#257de0", "#0e3d7e"])
    im = ax.pcolormesh(F.X[0], F.Y[0], np.where(V > 30, np.nan, V), cmap=cm, vmin=0, vmax=24, shading="nearest")
    for i in range(5):
        ax.plot([i, i], [0, 3], color="white", lw=1.3)
    for j in range(4):
        ax.plot([0, 4], [j, j], color="white", lw=1.3)
    ax.add_patch(Rectangle(box[:2], box[2] - box[0], box[3] - box[1], fc="none", ec=GREY, ls="--", lw=1.1))
    for k, q in enumerate(C):
        ax.add_patch(Circle(q, R.CYL_R, fc=ORANGE if k == 0 else "white", ec=INK, lw=1.2, zorder=4))
    for q in B:
        ax.add_patch(Rectangle((q[0] - 0.24, q[1] - 0.24), 0.48, 0.48, fc=GREY, ec=INK, lw=1.2, zorder=4))
    P = np.array(poses)
    ax.plot(P[:, 0], P[:, 1], "-o", color=INK, ms=4, lw=1.6, zorder=5)
    for k in (0, len(poses) - 1):
        outline(ax, poses[k], color=INK, alpha=0.10)
    ax.text(*(P[0] + [-0.35, 1.15, 0])[:2], "start", ha="center", weight="bold", bbox=dict(fc="white", ec="none", alpha=0.8, pad=1.5))
    ax.text(C[0][0] + 0.32, C[0][1] - 0.22, "chosen\ncylinder", fontsize=9, va="center", bbox=dict(fc="white", ec="none", alpha=0.8, pad=1.5))
    cb = fig.colorbar(im, ax=ax, shrink=0.8, pad=0.02)
    cb.set_label("expected cost to go (about 1 per move, plus risk)")
    cb.outline.set_visible(False)
    ax.set(aspect="equal", xlim=(-3.6, 6.6), ylim=(3.7, -2.5), xlabel="x (cells)", ylabel="y (cells)")
    save(fig, "05_route_planning.png")
    print("   expected moves at the start:", round(float(F.value(*start)), 1), "| moves drawn:", len(poses) - 1)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    scene(); perspective(); robot_frame(); grips(); route()
