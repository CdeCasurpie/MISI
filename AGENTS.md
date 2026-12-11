# Locomotion lab

- Run from the repo root: tests and tools resolve `scenarios/` and `out/` relative to the working directory. Use `make setup` to create `.venv` and install dependencies.
- The default rig resolves to this checkout's `assets/black.glb`, independent of the working directory. Rig tests and anatomy calibration depend on the original 178-bone model; check `assets/README.md` before public deployment.

## Verification

- `make test` includes only a subset of scenarios. Run one with `make test TESTS='tests/test_core.py::test_escenarios_criticos[z6_techos]'`. `make check` runs pytest then the full YAML battery.
- Use `make scenarios SCENARIO='z5_borde*'` to focus the headless runner. Pass a matching basename glob without the directory or `.yaml`; even focused runs overwrite the ignored `out/metrics.csv`.
- Use `.venv/bin/python -m lab.viewer` for interactive inspection (requires a display), or `.venv/bin/python -m tools.render_snapshots scenarios/z5_borde.yaml --times 4 5.4 5.8` for headless PNGs.

## Simulation boundary

- Keep `lab/core/` portable (NumPy and math, no I/O or engine dependencies). `lab/sim.py:make()` wires the bundled rig and `lab/world/` room geometry into `lab/core/cat.py:Cat`.
- `Cat.step()` advances one fixed tick (120 Hz by default). The viewer uses `lab/sim.py:FixedStepper` to accumulate render time and latch jump/sit events until a tick consumes them; the headless scenario runner drives ticks directly. Don't feed render delta into locomotion logic.

## Project site

- `make web` stages `out/web/` with the demo mesh, Python source and the native `z5_borde` reference, then serves it. Rebuild after changing the site or controller. `make web-video` records a free session with F8 (display + FFmpeg); `make web-video-auto` restores the scripted mobile clip. The manual Pages workflow omits both the live assets and clip by default; keep asset URLs relative.
