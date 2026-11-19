"""Carga el rig del gato desde el .glb original (solo lectura, no lo copia).

Escala: 1 unidad del glb = UNIT metros (calibrada: altura de hombro ≈ 0.25 m).
"""
from __future__ import annotations

import json
import os
import struct
from functools import lru_cache

import numpy as np

from lab.core.mathx import quat_to_mat
from lab.core.skeleton import SkeletonDesc

UNIT = 0.052
DEFAULT_GLB = os.path.expanduser(
    "~/Escritorio/UTEC/PFC1_Lima/cat_proj_test03/source_godot/assets/black.glb")

_COMP = {5126: ("f", 4), 5123: ("H", 2), 5121: ("B", 1), 5125: ("I", 4)}
_NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}


def _read_glb(path):
    with open(path, "rb") as f:
        data = f.read()
    jlen = struct.unpack("<I", data[12:16])[0]
    j = json.loads(data[20:20 + jlen])
    off = 20 + jlen
    blen = struct.unpack("<I", data[off:off + 4])[0]
    binary = data[off + 8: off + 8 + blen]
    return j, binary


def _accessor(j, binary, idx):
    a = j["accessors"][idx]
    bv = j["bufferViews"][a["bufferView"]]
    fmt, size = _COMP[a["componentType"]]
    nc = _NCOMP[a["type"]]
    start = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    stride = bv.get("byteStride", size * nc)
    dt = np.dtype("<" + fmt)
    if stride == size * nc:
        arr = np.frombuffer(binary, dtype=dt, count=a["count"] * nc, offset=start)
        return arr.reshape(a["count"], nc).astype(float if fmt == "f" else int)
    out = np.zeros((a["count"], nc))
    for k in range(a["count"]):
        out[k] = np.frombuffer(binary, dtype=dt, count=nc, offset=start + k * stride)
    return out


@lru_cache(maxsize=4)
def load_skeleton(path: str = DEFAULT_GLB, unit: float = UNIT) -> SkeletonDesc:
    j, _ = _read_glb(path)
    nodes = j["nodes"]
    joints = j["skins"][0]["joints"]
    jset = set(joints)
    parent_of = {}
    for i, n in enumerate(nodes):
        for c in n.get("children", []):
            parent_of[c] = i
    names, parents, Rl, tl = [], [], [], []
    idx_map = {}
    # el orden de `joints` no garantiza padres primero; ordenamos topológicamente
    order = []
    seen = set()

    def visit(i):
        if i in seen:
            return
        p = parent_of.get(i)
        if p in jset:
            visit(p)
        seen.add(i)
        order.append(i)

    for i in joints:
        visit(i)
    for i in order:
        n = nodes[i]
        idx_map[i] = len(names)
        names.append(n["name"])
        p = parent_of.get(i)
        parents.append(idx_map[p] if p in jset else -1)
        R = quat_to_mat(n.get("rotation", [0, 0, 0, 1]))
        S = np.diag(n.get("scale", [1, 1, 1]))
        Rl.append(R @ S)
        tl.append(np.array(n.get("translation", [0, 0, 0])) * unit)
    # NOTA: el nodo 'metarig' no tiene transformación (identidad), se ignora.
    return SkeletonDesc(names=names, parents=np.array(parents), rest_local_R=np.array(Rl),
                        rest_local_t=np.array(tl))


@lru_cache(maxsize=2)
def load_mesh(path: str = DEFAULT_GLB, unit: float = UNIT):
    """Vértices + skinning de la malla principal (para overlay y horneado)."""
    j, binary = _read_glb(path)
    prim = j["meshes"][0]["primitives"][0]
    attr = prim["attributes"]
    pos = _accessor(j, binary, attr["POSITION"]) * unit
    idx = _accessor(j, binary, prim["indices"]).reshape(-1) if "indices" in prim else None
    joints = _accessor(j, binary, attr["JOINTS_0"]).astype(int) if "JOINTS_0" in attr else None
    weights = _accessor(j, binary, attr["WEIGHTS_0"]) if "WEIGHTS_0" in attr else None
    skin_joint_names = [j["nodes"][k]["name"] for k in j["skins"][0]["joints"]]
    return dict(positions=pos, indices=idx, joints=joints, weights=weights,
                skin_joint_names=skin_joint_names)
