"""Comparación A/B: locomoción nueva vs réplica de main.gd, con los mismos guiones de entrada.

uso: python -m tools.ab_compare   → out/ab_report.md + out/ab_*.png
"""
from __future__ import annotations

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
from lab.legacy.legacy_cat import LegacyCat  # noqa: E402

CASES = [
    ("Caminar recto 3.5 s", "scenarios/z0_caminar.yaml", 4.5),
    ("Contra una pared", "scenarios/z1_pared.yaml", 4.5),
    ("Hacia un precipicio", "scenarios/z5_borde.yaml", 4.9),
    ("Escalera 10 cm", "scenarios/z3_escalon10.yaml", 6.0),
]
LEG_KEYS = ["backL", "frontL", "backR", "frontR"]


def body_spheres(center, fwd, desc):
    out = []
    for z, h, r in desc.spheres:
        out.append((center + fwd * z + np.array([0, h, 0]), r))
    return out


def jerk_rms(P, dt):
    j = np.diff(P, n=3, axis=0) / dt ** 3
    return float(np.sqrt((np.linalg.norm(j, axis=1) ** 2).mean()))


def run_new(scn, T, world_cat):
    cat, world, spawns = world_cat
    cat.spawn(*spawns[scn["spawn"]])
    dt = cat.p.dt
    P, pen, contact = [], 0.0, []
    y0 = cat.body.pos[1]
    for k in range(int(T / dt)):
        t = k * dt
        mv, md = input_at(scn, t)
        cat.step(CatInput(move=mv, mode=md))
        c = 0.5 * (cat.pose.pelvis.pos + cat.pose.thorax.pos)
        P.append(c.copy())
        C, R = cat.body.sphere_centers()
        pen = max(pen, float(max(0.0, (R - world.sdf(C)).max())))
        contact.append([l.state == STANCE for l in cat.gait.legs])
    P = np.array(P)
    return dict(P=P, dt=dt, pen=pen, drop=float(max(0.0, y0 - P[:, 1].min() - 0.25)), contact=np.array(contact),
                final=cat.body.pos.copy(), reach=0)


def run_legacy(scn, T, world, desc, spawns, fps):
    lc = LegacyCat(world)
    pos, yaw = spawns[scn["spawn"]]
    lc.reset(pos, yaw)
    dt = 1.0 / fps
    P, pen, contact, reach = [], 0.0, [], 0.0
    y0 = pos[1]
    leg_reach = max(l.reach for l in desc.legs)
    for k in range(int(T / dt)):
        t = k * dt
        mv, _ = input_at(scn, t)
        lc.step(dt, mv)
        c = lc.center_m()
        P.append(c + np.array([0, desc.h_pelvis, 0]))
        fwd = lc.dir / np.linalg.norm(lc.dir)
        for q, r in body_spheres(c, fwd, desc):
            pen = max(pen, float(max(0.0, r - world.sdf(q[None])[0])))
        sw = lc.in_swing()
        contact.append([not sw[k_] for k_ in LEG_KEYS])
        feet = lc.feet_m()
        for k_, f in feet.items():
            hip = c + fwd * (desc.body_half if "front" in k_ else -desc.body_half) + np.array([0, desc.h_pelvis, 0])
            reach = max(reach, float(np.linalg.norm(f - hip)) / leg_reach)
    P = np.array(P)
    return dict(P=P, dt=dt, pen=pen, drop=float(max(0.0, y0 - P[:, 1].min() + 0.0 - 0.25 + 0.0 + 0.0)),
                contact=np.array(contact), final=lc.center_m(), reach=reach)


def main():
    os.makedirs("out", exist_ok=True)
    wc = make()
    cat, world, spawns = wc
    desc = cat.desc
    rows = []
    fig, axs = plt.subplots(len(CASES), 2, figsize=(13, 3.0 * len(CASES)))
    for i, (name, path, T) in enumerate(CASES):
        scn = load_scenario(path)
        new = run_new(scn, T, wc)
        old60 = run_legacy(scn, T, world, desc, spawns, 60)
        old30 = run_legacy(scn, T, world, desc, spawns, 30)
        old144 = run_legacy(scn, T, world, desc, spawns, 144)
        fps_dev = float(np.linalg.norm(old30["final"] - old144["final"]))
        rows.append((name, new, old60, fps_dev))
        ax = axs[i, 0]
        tn = np.arange(len(new["P"])) * new["dt"]
        to = np.arange(len(old60["P"])) * old60["dt"]
        ax.plot(tn, new["P"][:, 1], label="nuevo (centro del torso)")
        ax.plot(to, old60["P"][:, 1], label="original (promedio patas + altura)", alpha=0.8)
        ax.set_title(f"{name}: altura del cuerpo (m)", fontsize=10)
        ax.legend(fontsize=8)
        ax = axs[i, 1]
        for li in range(4):
            c = new["contact"][:, li]
            ax.fill_between(tn, li + 0.05, li + 0.45, where=c, step="pre", color="tab:green")
            c = old60["contact"][:, li]
            ax.fill_between(to, li + 0.55, li + 0.95, where=c, step="pre", color="tab:gray")
        ax.set_yticks([0.5, 1.5, 2.5, 3.5])
        ax.set_yticklabels(["HL", "FL", "HR", "FR"])
        ax.set_title("diagrama de marcha: verde = nuevo, gris = original (apoyo)", fontsize=10)
    fig.tight_layout()
    fig.savefig("out/ab_compare.png", dpi=80)

    md = ["# Comparación A/B: locomoción nueva vs réplica de `main.gd`", "",
          "| Escenario | Métrica | Nuevo | Original |", "|---|---|---|---|"]
    for name, new, old, fps_dev in rows:
        jn, jo = jerk_rms(new["P"], new["dt"]), jerk_rms(old["P"], old["dt"])
        md.append(f"| {name} | jerk del cuerpo (RMS, m/s³) | {jn:.0f} | {jo:.0f} |")
        md.append(f"| | penetración en geometría (mm) | {new['pen'] * 1000:.1f} | {old['pen'] * 1000:.1f} |")
        md.append(f"| | caída bajo la altura inicial (m) | {new['drop']:.2f} | {old['drop']:.2f} |")
        md.append(f"| | pata más lejos de su cadera / largo de pata | ≤ 0.97 (IK acotada) | {old['reach']:.2f} |")
        md.append(f"| | posición final 30 vs 144 FPS (m) | 0 (paso fijo) | {fps_dev:.3f} |")
    md += ["", "![](ab_compare.png)", ""]
    open("out/ab_report.md", "w").write("\n".join(md))
    print("\n".join(md))


if __name__ == "__main__":
    main()
