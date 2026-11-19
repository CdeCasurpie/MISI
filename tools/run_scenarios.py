"""Corre todos los escenarios, verifica expectativas y guarda métricas (out/metrics.csv).

uso: python -m tools.run_scenarios [patron]
"""
from __future__ import annotations

import csv
import glob
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from lab.sim import load_scenario, run_scenario, make  # noqa: E402


def check(scn, cat, tel, trace):
    exp = scn.get("expect", {})
    m = tel.metrics()
    fails = []
    if exp.get("no_falls") and m["caidas_no_pedidas"] > 0:
        fails.append(f"caídas no pedidas = {m['caidas_no_pedidas']}")
    if "max_penetration_mm" in exp and m["penetracion_max_mm"] > exp["max_penetration_mm"]:
        fails.append(f"penetración {m['penetracion_max_mm']:.1f} mm")
    if "jumps_ok" in exp and m["saltos_ok"] < exp["jumps_ok"]:
        fails.append(f"saltos ok {m['saltos_ok']}/{exp['jumps_ok']}")
    if "max_z" in exp and trace[:, 2].max() > exp["max_z"]:
        fails.append(f"z máx {trace[:, 2].max():.2f} > {exp['max_z']}")
    if "min_z" in exp and trace[-1, 2] < exp["min_z"]:
        fails.append(f"z final {trace[-1, 2]:.2f} < {exp['min_z']}")
    if "final_y_min" in exp and trace[-1, 1] < exp["final_y_min"]:
        fails.append(f"y final {trace[-1, 1]:.2f} < {exp['final_y_min']}")
    if "final_y_max" in exp and trace[-1, 1] > exp["final_y_max"]:
        fails.append(f"y final {trace[-1, 1]:.2f} > {exp['final_y_max']}")
    for t, st in exp.get("state_at", []):
        k = min(range(len(tel.rows)), key=lambda i: abs(tel.rows[i]["t"] - t))
        if tel.rows[k]["state"] != st:
            fails.append(f"estado en t={t}: {tel.rows[k]['state']} (esperado {st})")
    if m["violaciones_alcance"] > 0:
        fails.append(f"violaciones de alcance IK = {m['violaciones_alcance']}")
    return m, fails


def main():
    pat = sys.argv[1] if len(sys.argv) > 1 else "*"
    files = sorted(glob.glob(f"scenarios/{pat}.yaml"))
    cat, _, spawns = make()
    os.makedirs("out", exist_ok=True)
    rows = []
    n_fail = 0
    for f in files:
        scn = load_scenario(f)
        t0 = time.time()
        cat2, tel, trace = run_scenario(scn, cat=None, spawns=spawns)
        m, fails = check(scn, cat2, tel, trace)
        status = "OK " if not fails else "FAIL"
        n_fail += bool(fails)
        print(f"[{status}] {os.path.basename(f):26s} {time.time()-t0:5.1f}s  pos_final={trace[-1].round(2)}  "
              f"jerk={m.get('jerk_torax_rms', 0):6.1f}  pen={m['penetracion_max_mm']:.1f}mm  "
              f"desliz_p99={m['desliz_visual_p99_mm']:.1f}mm  " + ("; ".join(fails)))
        rows.append(dict(escenario=os.path.basename(f), ok=not fails, **m, fallas="; ".join(fails)))
    with open("out/metrics.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"\n{len(files) - n_fail}/{len(files)} escenarios OK  → out/metrics.csv")
    return n_fail


if __name__ == "__main__":
    sys.exit(main())
