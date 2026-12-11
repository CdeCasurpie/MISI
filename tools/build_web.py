"""Stage the static site and optionally compile the first live station."""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
import shutil
from zipfile import ZIP_DEFLATED, ZipFile


ROOT = Path(__file__).resolve().parents[1]
SOURCES = ("lab/__init__.py", "lab/core/*.py", "lab/rig/__init__.py", "lab/rig/gltf_loader.py",
           "lab/world/*.py", "lab/sim.py", "lab/web_demo.py", "tools/__init__.py", "tools/run_scenarios.py")


def demo_config():
    from lab.rig.gltf_loader import DEFAULT_GLB
    from lab.rig.skin import SkinnedMesh
    from lab.sim import load_scenario, make, run_scenario
    from tools.run_scenarios import check

    scenario = load_scenario(ROOT / "scenarios/z5_borde.yaml")
    cat, world, spawns = make(seed=scenario.get("seed", 1))
    cat, telemetry, trace = run_scenario(scenario, cat=cat, spawns=spawns)
    _, fails = check(scenario, cat, telemetry, trace)
    if fails:
        raise RuntimeError(f"The desktop reference does not pass: {fails}")
    sk = cat.sk
    mesh = SkinnedMesh(sk)
    arrays = (mesh.pos.astype("<f4"), mesh.nrm.astype("<f4"), mesh.weights.astype("<f4"),
              mesh.joints.astype("<u2"), mesh.idx.astype("<u2"))
    if len(mesh.pos) > 65536:
        raise ValueError("The web mesh format expects 16-bit indices")
    # Sample every 12 ticks (100 ms) and include the final tick.
    indices = sorted({*range(0, len(trace), 12), len(trace) - 1})
    config = dict(
        format=1,
        rig_sha256=sha256(Path(DEFAULT_GLB).read_bytes()).hexdigest(),
        scenario=scenario,
        skeleton=dict(names=sk.names, parents=sk.parents.tolist(),
                      local_r=sk.rest_local_R.tolist(), local_t=sk.rest_local_t.tolist(),
                      rest_r=sk.rest_global_R.tolist(), rest_t=sk.rest_global_t.tolist()),
        mesh=dict(vertices=len(mesh.pos), indices=len(mesh.idx)),
        boxes=[dict(center=c.tolist(), half=h.tolist(), rotation=r.ravel().tolist())
               for c, h, r in zip(world.C, world.H, world.R)],
        reference=dict(indices=indices, positions=trace[indices].tolist(),
                       states=[telemetry.rows[i]["state"] for i in indices]),
    )
    return config, b"".join(a.tobytes() for a in arrays)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=ROOT / "out" / "web")
    ap.add_argument("--demo", action="store_true", help="Include the original rig's derived web mesh")
    a = ap.parse_args()
    site = ROOT / "site"
    out = a.out.resolve()
    # Require a fresh staging location for publishing without the mesh.
    if not a.demo and (out / "demo-data").exists():
        ap.error("choose a fresh --out when staging without --demo")
    if out == site or site in out.parents:
        ap.error("stage outside site/")
    shutil.copytree(site, out, dirs_exist_ok=True)
    report = out / "documento"
    report.mkdir(exist_ok=True)
    for name in ("memoria.pdf", "portada.jpg"):
        shutil.copy2(ROOT / "documento" / name, report / name)
    if a.demo:
        config, mesh = demo_config()
        data = out / "demo-data"
        data.mkdir(exist_ok=True)
        (data / "station.json").write_text(json.dumps(config, separators=(",", ":"), allow_nan=False),
                                          encoding="utf-8")
        (data / "mesh.bin").write_bytes(mesh)
        with ZipFile(data / "controller.zip", "w", compression=ZIP_DEFLATED) as archive:
            for pattern in SOURCES:
                for source in sorted(ROOT.glob(pattern)):
                    archive.write(source, source.relative_to(ROOT))
    (out / "site-config.json").write_text(json.dumps({"live_demo": a.demo}), encoding="utf-8")
    print(f"Site staged at {out} (live demo: {'yes' if a.demo else 'no'})")


if __name__ == "__main__":
    main()
