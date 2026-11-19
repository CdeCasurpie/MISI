"""Skinning lineal (LBS) de la malla real del gato sobre el esqueleto animado (solo visualización)."""
from __future__ import annotations

import numpy as np

from lab.rig.gltf_loader import _read_glb, _accessor, DEFAULT_GLB, UNIT


class SkinnedMesh:
    def __init__(self, skeleton, path=DEFAULT_GLB, unit=UNIT):
        j, b = _read_glb(path)
        prim = j["meshes"][0]["primitives"][0]
        a = prim["attributes"]
        self.pos = _accessor(j, b, a["POSITION"]) * unit
        self.nrm = _accessor(j, b, a["NORMAL"])
        self.idx = _accessor(j, b, prim["indices"]).reshape(-1).astype(np.int32)
        jn = _accessor(j, b, a["JOINTS_0"]).astype(int)
        w = _accessor(j, b, a["WEIGHTS_0"])
        w = w / np.maximum(w.sum(1, keepdims=True), 1e-9)
        names = [j["nodes"][k]["name"] for k in j["skins"][0]["joints"]]
        remap = np.array([skeleton.index[n] for n in names])
        self.joints = remap[jn]
        self.weights = w
        self.sk = skeleton

    def deform(self, Gt, GR):
        sk = self.sk
        # S_j = G_j · Rest_j^-1  (bind pose == pose de reposo, verificado)
        Rr = sk.rest_global_R
        R = GR @ np.transpose(Rr, (0, 2, 1))
        t = Gt - np.einsum("nij,nj->ni", R, sk.rest_global_t)
        Rv = R[self.joints]                       # (V,4,3,3)
        tv = t[self.joints]                       # (V,4,3)
        p = np.einsum("vkij,vj->vki", Rv, self.pos) + tv
        n = np.einsum("vkij,vj->vki", Rv, self.nrm)
        P = (p * self.weights[..., None]).sum(1)
        N = (n * self.weights[..., None]).sum(1)
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-9)
        return P, N
