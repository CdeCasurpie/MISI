import math
import numpy as np
import pytest

from lab.core import mathx as mx
from lab.core.brain import CatInput
from lab.rig.gltf_loader import load_skeleton
from lab.sim import make, FixedStepper, load_scenario, run_scenario


def test_rig_dimensiones():
    sk = load_skeleton()
    assert len(sk.names) == 178
    assert abs(sk.head("upper_arm.L")[1] + 0.03 - 0.24) < 0.03      # hombro ~0.24 m
    assert sk.chain("tail.001", "tail")[-1] == "tail.005"


def test_ik_dos_huesos_alcanza_y_respeta_polo():
    root = np.zeros(3)
    tgt = np.array([0.0, -0.15, 0.05])
    mid, end, dist, ok = mx.two_bone_ik(root, tgt, 0.1, 0.09, pole=np.array([0, 0, -1.0]))
    assert ok and np.allclose(end, tgt, atol=1e-6)
    assert abs(np.linalg.norm(mid - root) - 0.1) < 1e-6 and abs(np.linalg.norm(end - mid) - 0.09) < 1e-6
    assert mid[2] < 0.05            # se dobla hacia el polo (atrás)


def test_frame_match_alinea_direccion():
    Q = mx.frame_match(np.array([0, 0, 1.0]), np.array([1.0, 0, 0]), np.array([0, 1.0, 1.0]), np.array([1.0, 0, 0]))
    assert np.allclose(Q @ np.array([0, 0, 1.0]), mx.normalize(np.array([0, 1.0, 1.0])))
    assert np.allclose(Q @ Q.T, np.eye(3), atol=1e-9)


def test_invariancia_fps():
    finals = []
    for fdt in (1 / 30, 1 / 60, 1 / 144):
        cat, _, sp = make()
        cat.spawn(*sp["Z0_libre"])
        st = FixedStepper(cat)
        steps = 0
        inp = CatInput(move=np.array([0.3, 1.0]), mode="walk")
        while steps < 300:
            steps += st.advance(fdt, inp)
        while steps > 300:     # nunca ocurre: el acumulador no adelanta pasos
            raise AssertionError
        finals.append(cat.body.pos.copy())
    assert np.allclose(finals[0], finals[1], atol=1e-9) and np.allclose(finals[0], finals[2], atol=1e-9)


@pytest.mark.parametrize("name", ["z1_pared", "z5_borde_correr", "z5_borde_diagonal", "z6_techos", "z3_escalon10"])
def test_escenarios_criticos(name):
    from tools.run_scenarios import check
    scn = load_scenario(f"scenarios/{name}.yaml")
    cat, tel, trace = run_scenario(scn, skeleton_every=8)
    m, fails = check(scn, cat, tel, trace)
    assert not fails, fails
