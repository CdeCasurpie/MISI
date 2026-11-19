"""Modelo de esqueleto puro (sin I/O). Lo construye `lab.rig.gltf_loader`.

Representación de pose: para cada hueso controlado se da una rotación GLOBAL
relativa a su pose de reposo, Q_b (3x3): R_global_b = Q_b · R_rest_global_b.
Los huesos sin Q siguen rígidamente a su padre (R_global = R_global_padre · R_rest_local).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import numpy as np


@dataclass
class SkeletonDesc:
    names: list
    parents: np.ndarray          # (N,) índice del padre, -1 = raíz
    rest_local_R: np.ndarray     # (N,3,3)
    rest_local_t: np.ndarray     # (N,3) en metros
    rest_global_R: np.ndarray = None
    rest_global_t: np.ndarray = None
    index: dict = field(default_factory=dict)
    order: list = None           # orden topológico

    def __post_init__(self):
        self.index = {n: i for i, n in enumerate(self.names)}
        n = len(self.names)
        self.order = []
        seen = set()

        def visit(i):
            if i in seen:
                return
            p = self.parents[i]
            if p >= 0:
                visit(p)
            seen.add(i)
            self.order.append(i)

        for i in range(n):
            visit(i)
        depth = np.zeros(n, int)
        for i in self.order:
            p = self.parents[i]
            depth[i] = 0 if p < 0 else depth[p] + 1
        self.levels = [np.nonzero(depth == d)[0] for d in range(depth.max() + 1)]
        if self.rest_global_R is None:
            self.rest_global_R = np.zeros((n, 3, 3))
            self.rest_global_t = np.zeros((n, 3))
            for i in self.order:
                p = self.parents[i]
                if p < 0:
                    self.rest_global_R[i] = self.rest_local_R[i]
                    self.rest_global_t[i] = self.rest_local_t[i]
                else:
                    self.rest_global_R[i] = self.rest_global_R[p] @ self.rest_local_R[i]
                    self.rest_global_t[i] = self.rest_global_t[p] + self.rest_global_R[p] @ self.rest_local_t[i]

    def i(self, name):
        return self.index[name]

    def head(self, name):
        return self.rest_global_t[self.index[name]].copy()

    def children(self, idx):
        return [k for k in range(len(self.names)) if self.parents[k] == idx]

    def chain(self, start, prefix):
        """Recorre la cadena desde `start` siguiendo el hijo cuyo nombre empieza con `prefix`."""
        out = [start]
        cur = self.index[start]
        while True:
            ch = [c for c in self.children(cur) if self.names[c].startswith(prefix)]
            if not ch:
                return out
            cur = ch[0]
            out.append(self.names[cur])


def forward_kinematics(desc: SkeletonDesc, Q: dict, root_pos: np.ndarray):
    """Calcula posiciones (N,3) y rotaciones globales (N,3,3), vectorizado por niveles del árbol.

    `Q`: {indice: matriz delta global}. `root_pos`: posición mundial de la cabeza del hueso raíz.
    """
    n = len(desc.names)
    G_R = np.zeros((n, 3, 3))
    G_t = np.zeros((n, 3))
    has = np.zeros(n, bool)
    QR = np.zeros((n, 3, 3))
    if Q:
        idx = np.fromiter(Q.keys(), int)
        has[idx] = True
        QR[idx] = np.einsum("nij,njk->nik", np.array(list(Q.values())), desc.rest_global_R[idx])
    for lvl in desc.levels:
        par = desc.parents[lvl]
        root = par < 0
        if root.all():
            G_t[lvl] = root_pos
            G_R[lvl] = np.where(has[lvl, None, None], QR[lvl], desc.rest_global_R[lvl])
            continue
        G_t[lvl] = G_t[par] + np.einsum("nij,nj->ni", G_R[par], desc.rest_local_t[lvl])
        rigid = np.einsum("nij,njk->nik", G_R[par], desc.rest_local_R[lvl])
        G_R[lvl] = np.where(has[lvl, None, None], QR[lvl], rigid)
    return G_t, G_R


def local_rotations(desc: SkeletonDesc, G_R: np.ndarray) -> np.ndarray:
    """Rotaciones locales (para hornear animación glTF)."""
    L = np.zeros_like(G_R)
    for i in range(len(desc.names)):
        p = desc.parents[i]
        L[i] = G_R[i] if p < 0 else G_R[p].T @ G_R[i]
    return L
