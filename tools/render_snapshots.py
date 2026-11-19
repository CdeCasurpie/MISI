"""Renderiza instantáneas del esqueleto (vista lateral + superior) de un escenario a PNG.

uso: python -m tools.render_snapshots scenarios/z0_caminar.yaml --times 1 1.2 1.4 --out out/snap.png
"""
from __future__ import annotations

import argparse
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lab.sim import make, load_scenario, input_at  # noqa: E402
from lab.core.brain import CatInput  # noqa: E402
from lab.core.legs import STANCE  # noqa: E402

SKIP_PREFIX = ("face", "nose", "lip", "jaw", "chin", "brow", "lid", "forehead", "temple", "cheek", "eye",
               "teeth", "tongue", "ear", "f_palm", "f_pinky", "f_index", "f_middle", "f_ring", "r_palm",
               "r_pinky", "r_index", "r_middle", "r_ring", "Breast", "belly", "pelvis.C")


HEAD_KEEP = {"face", "nose", "ear.L", "ear.R", "ear.L.001", "ear.R.001", "jaw", "nose.002", "nose.004"}


def bone_segments(sk, Gt):
    segs = []
    keep = lambda n: n in HEAD_KEEP or not n.startswith(SKIP_PREFIX)
    for i, n in enumerate(sk.names):
        p = sk.parents[i]
        if p < 0 or not keep(n) or not keep(sk.names[p]):
            continue
        segs.append((Gt[p], Gt[i], n))
    return segs


def draw_world_side(ax, world, x0, x1, z0, z1, axis="z"):
    for c, h, R in zip(world.C, world.H, world.R):
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * h
        w = corners @ R.T + c
        if w[:, 0].max() < x0 or w[:, 0].min() > x1 or w[:, 2].max() < z0 or w[:, 2].min() > z1:
            continue
        if axis == "z":
            pts = w[:, [2, 1]]
        else:
            pts = w[:, [2, 0]]
        from scipy.spatial import ConvexHull
        try:
            hull = ConvexHull(pts)
            poly = pts[hull.vertices]
            ax.fill(poly[:, 0], poly[:, 1], color=(0.75, 0.75, 0.78), alpha=0.6, zorder=0)
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scenario")
    ap.add_argument("--times", type=float, nargs="+", required=True)
    ap.add_argument("--out", default="out/snap.png")
    ap.add_argument("--span", type=float, default=0.7)
    a = ap.parse_args()
    scn = load_scenario(a.scenario)
    cat, world, spawns = make(scn.get("seed", 1))
    pos, yaw = spawns[scn["spawn"]]
    cat.spawn(pos, yaw)
    events = sorted(scn.get("events", []), key=lambda e: e["t"])
    times = sorted(a.times)
    snaps = []
    dt = cat.p.dt
    ei = 0
    k = 0
    while times:
        t = k * dt
        move, mode = input_at(scn, t)
        jump = sit = False
        while ei < len(events) and events[ei]["t"] <= t:
            jump |= bool(events[ei].get("jump"))
            sit |= bool(events[ei].get("sit"))
            ei += 1
        cat.step(CatInput(move=move, mode=mode, jump=jump, sit=sit))
        if t >= times[0]:
            Gt, _ = cat.skeleton()
            snaps.append((t, Gt.copy(), [(l.foot.copy(), l.state) for l in cat.gait.legs], cat.brain.state,
                          cat.body.pos.copy()))
            times.pop(0)
        k += 1
    n = len(snaps)
    fig, axs = plt.subplots(2, n, figsize=(3.6 * n, 6.4), squeeze=False)
    for col, (t, Gt, feet, st, bp) in enumerate(snaps):
        for row, axis in enumerate(("z", "x")):
            ax = axs[row, col]
            cx, cz = bp[0], bp[2]
            s = a.span
            draw_world_side(ax, world, cx - s, cx + s, cz - s, cz + s, axis)
            for p0, p1, name in bone_segments(cat.sk, Gt):
                col_ = "tab:blue"
                if name.startswith(("thigh", "shin", "foot", "r_toe")):
                    col_ = "tab:red" if name.endswith("L") else "tab:pink"
                elif name.startswith(("shoulder", "upper_arm", "forearm", "hand", "f_toe")):
                    col_ = "tab:green" if name.endswith("L") else "tab:olive"
                elif name.startswith("tail"):
                    col_ = "tab:purple"
                if axis == "z":
                    ax.plot([p0[2], p1[2]], [p0[1], p1[1]], color=col_, lw=2)
                else:
                    ax.plot([p0[2], p1[2]], [p0[0], p1[0]], color=col_, lw=2)
            for f, stt in feet:
                c = "limegreen" if stt == STANCE else "orange"
                if axis == "z":
                    ax.plot(f[2], f[1], "o", color=c, ms=6)
                else:
                    ax.plot(f[2], f[0], "o", color=c, ms=6)
            ax.set_aspect("equal")
            if axis == "z":
                ax.set_xlim(cz - s, cz + s)
                ax.set_ylim(bp[1] - 0.15, bp[1] + 0.55)
                ax.set_title(f"t={t:.2f}s {st}\nlateral (z,y)", fontsize=9)
            else:
                ax.set_xlim(cz - s, cz + s)
                ax.set_ylim(cx - 0.35, cx + 0.35)
                ax.set_title("superior (z,x)", fontsize=9)
            ax.tick_params(labelsize=7)
    fig.tight_layout()
    os.makedirs(os.path.dirname(a.out) or ".", exist_ok=True)
    fig.savefig(a.out, dpi=90)
    print(a.out)


if __name__ == "__main__":
    main()
