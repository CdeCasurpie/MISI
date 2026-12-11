import numpy as np

from lab.web_demo import WebDemo
from tools.build_web import demo_config


def test_web_station_matches_desktop_reference():
    config, mesh = demo_config()
    vertices, indices = config["mesh"]["vertices"], config["mesh"]["indices"]
    assert len(mesh) == 48 * vertices + 2 * indices
    assert np.frombuffer(mesh, dtype="<u2", offset=48 * vertices).max() < vertices

    demo = WebDemo(config)
    demo.reset("benchmark")
    # Render frames need not represent a constant number of simulation ticks.
    batches = (1, 3, 8, 2)
    for i in range(1000):
        demo.advance(batches[i % len(batches)], [1, 0], "run", True, True)
        frame = demo.snapshot(debug=i % 3 == 0)
        if frame["result"] is not None:
            break
    assert frame["tick"] == frame["total"] == 1080
    assert frame["result"]["fails"] == []
    assert frame["result"]["metrics"]["saltos_ok"] == 1
    assert frame["result"]["drift_mm"] < 1e-6
    assert frame["result"]["state_changes"] == 0
    assert demo.pose.shape == (178, 12)

    demo.reset("free")
    demo.advance(60, [0, 1], "walk", False, False)
    frame = demo.snapshot(debug=True)
    assert frame["position"][2] > -.6
    assert frame["result"] is None
    assert frame["contacts"]
