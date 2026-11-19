"""Mundo de pruebas hecho de cajas orientadas (OBB).

Implementa la interfaz `WorldQuery` (ver lab/core/interfaces.py):
  * raycast exacto (slabs) vectorizado sobre todas las cajas
  * SDF exacto + gradiente para resolver penetraciones de esferas
En Godot/Unreal esto se reemplaza por intersect_ray / shape queries del motor.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass
class Hit:
    pos: np.ndarray
    normal: np.ndarray
    dist: float
    box: int


def _rot(yaw=0.0, pitch=0.0, roll=0.0):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    return Ry @ Rx @ Rz


class BoxWorld:
    def __init__(self):
        self._C, self._H, self._R, self.colors, self.tags = [], [], [], [], []
        self.C = self.H = self.R = None

    # ------------------------------------------------------------- construcción
    def add_box(self, center, half, yaw=0.0, pitch=0.0, roll=0.0, color=(150, 155, 165), tag=""):
        self._C.append(np.array(center, float))
        self._H.append(np.array(half, float))
        self._R.append(_rot(yaw, pitch, roll))
        self.colors.append(color)
        self.tags.append(tag)
        self.C = np.array(self._C)
        self.H = np.array(self._H)
        self.R = np.array(self._R)
        return len(self._C) - 1

    def add_block(self, xmin, xmax, ymin, ymax, zmin, zmax, **kw):
        c = [(xmin + xmax) / 2, (ymin + ymax) / 2, (zmin + zmax) / 2]
        h = [(xmax - xmin) / 2, (ymax - ymin) / 2, (zmax - zmin) / 2]
        return self.add_box(c, h, **kw)

    def add_ramp(self, x0, z0, length, width, height, yaw=0.0, thickness=0.05, **kw):
        """Rampa que sube `height` a lo largo de `length` en dirección +Z (rotada por yaw)."""
        ang = math.atan2(height, length)
        L = math.hypot(length, height)
        # centro de la cara superior a mitad de la rampa, luego bajamos por el espesor
        mid = np.array([0.0, height / 2, length / 2])
        n = np.array([0.0, math.cos(ang), -math.sin(ang)])
        c_local = mid - n * thickness
        R = _rot(yaw)
        c = np.array([x0, 0.0, z0]) + R @ c_local
        return self.add_box(c, [width / 2, thickness, L / 2], yaw=yaw, pitch=-ang, **kw)

    # ------------------------------------------------------------------ consultas
    def _local(self, P):
        D = P[:, None, :] - self.C[None, :, :]                  # (k,N,3)
        return np.einsum("nji,knj->kni", self.R, D)             # R^T·d

    def sdf(self, P):
        """Distancia con signo (k,) al mundo para puntos P (k,3)."""
        P = np.atleast_2d(P)
        q = np.abs(self._local(P)) - self.H[None]
        outside = np.linalg.norm(np.maximum(q, 0.0), axis=2)
        inside = np.minimum(q.max(axis=2), 0.0)
        return (outside + inside).min(axis=1)

    def sdf_grad(self, P, h=1e-4):
        P = np.atleast_2d(P)
        k = len(P)
        offs = np.array([[h, 0, 0], [-h, 0, 0], [0, h, 0], [0, -h, 0], [0, 0, h], [0, 0, -h]])
        Q = (P[:, None, :] + offs[None]).reshape(-1, 3)
        d = self.sdf(np.vstack([P, Q]))
        d0 = d[:k]
        dd = d[k:].reshape(k, 6)
        g = np.stack([dd[:, 0] - dd[:, 1], dd[:, 2] - dd[:, 3], dd[:, 4] - dd[:, 5]], axis=1) / (2 * h)
        n = g / np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
        return d0, n

    def raycast(self, origin, direction, max_dist):
        o = np.asarray(origin, float)
        d = np.asarray(direction, float)
        d = d / np.linalg.norm(d)
        ol = np.einsum("nji,nj->ni", self.R, o[None] - self.C)
        dl = np.einsum("nji,j->ni", self.R, d)
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = np.where(np.abs(dl) > 1e-12, 1.0 / dl, 1e12)
            t1 = (-self.H - ol) * inv
            t2 = (self.H - ol) * inv
        tmin_ax = np.minimum(t1, t2)
        tmax_ax = np.maximum(t1, t2)
        tmin = tmin_ax.max(axis=1)
        tmax = tmax_ax.min(axis=1)
        ok = (tmax >= tmin) & (tmin >= 0.0) & (tmin <= max_dist)   # origen dentro de una caja: se ignora
        if not ok.any():
            return None
        cand = np.where(ok, tmin, np.inf)
        b = int(np.argmin(cand))
        t = float(cand[b])
        ax = int(np.argmax(tmin_ax[b]))
        nl = np.zeros(3)
        nl[ax] = -math.copysign(1.0, dl[b, ax])
        n = self.R[b] @ nl
        return Hit(pos=o + d * t, normal=n, dist=t, box=b)

    def ground(self, x, z, y_from, depth):
        """Rayo vertical hacia abajo desde (x, y_from, z)."""
        return self.raycast((x, y_from, z), (0.0, -1.0, 0.0), depth)

    def ceiling(self, x, z, y_from, height):
        return self.raycast((x, y_from, z), (0.0, 1.0, 0.0), height)
