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

    # ---------------------------------------------------------------- broadphase
    def focus(self, center, radius=3.5):
        """Restringe las consultas a las cajas cuyo AABB está a menos de `radius` de `center`.

        Se recalcula solo si el centro se movió más de radius/4 (barato de llamar cada tick).
        """
        if self.C is None:
            return
        center = np.asarray(center, float)
        if getattr(self, "_fc", None) is not None and np.linalg.norm(center - self._fc) < radius * 0.25 \
                and self._fr == radius and self._fn == len(self.C):
            return
        ext = np.einsum("nij,nj->ni", np.abs(self.R), self.H)          # semiejes del AABB
        d = np.maximum(np.abs(center[None] - self.C) - ext, 0.0)
        keep = np.linalg.norm(d, axis=1) <= radius
        self._active = np.nonzero(keep)[0]
        self._fc, self._fr, self._fn = center.copy(), radius, len(self.C)

    def _arrays(self):
        a = getattr(self, "_active", None)
        if a is None or getattr(self, "_fn", -1) != len(self.C):
            return self.C, self.H, self.R, None
        return self.C[a], self.H[a], self.R[a], a

    # ------------------------------------------------------------------ consultas
    def sdf(self, P):
        """Distancia con signo (k,) al mundo para puntos P (k,3)."""
        P = np.atleast_2d(P)
        C, H, R, _ = self._arrays()
        if len(C) == 0:
            return np.full(len(P), 1e3)
        D = P[:, None, :] - C[None, :, :]
        L = np.einsum("nji,knj->kni", R, D)
        q = np.abs(L) - H[None]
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

    def raycast_many(self, O, Dirs, max_dist):
        """Rayos en lote. Devuelve (t, pos, normal, hit_mask); t = inf si no hay impacto."""
        O = np.atleast_2d(np.asarray(O, float))
        Dirs = np.atleast_2d(np.asarray(Dirs, float))
        k = len(O)
        if len(Dirs) == 1 and k > 1:
            Dirs = np.repeat(Dirs, k, axis=0)
        Dirs = Dirs / np.linalg.norm(Dirs, axis=1, keepdims=True)
        md = np.broadcast_to(np.asarray(max_dist, float), (k,))
        C, H, R, _ = self._arrays()
        if len(C) == 0:
            return np.full(k, np.inf), np.zeros((k, 3)), np.zeros((k, 3)), np.zeros(k, bool)
        ol = np.einsum("nji,knj->kni", R, O[:, None, :] - C[None])
        dl = np.einsum("nji,kj->kni", R, Dirs)
        with np.errstate(divide="ignore", invalid="ignore"):
            inv = np.where(np.abs(dl) > 1e-12, 1.0 / np.where(np.abs(dl) > 1e-12, dl, 1.0), 1e12)
            t1 = (-H[None] - ol) * inv
            t2 = (H[None] - ol) * inv
        tmin_ax = np.minimum(t1, t2)
        tmin = tmin_ax.max(axis=2)
        tmax = np.maximum(t1, t2).min(axis=2)
        ok = (tmax >= tmin) & (tmin >= 0.0) & (tmin <= md[:, None])   # origen dentro de una caja: se ignora
        cand = np.where(ok, tmin, np.inf)
        b = np.argmin(cand, axis=1)
        rows = np.arange(k)
        t = cand[rows, b]
        hit = np.isfinite(t)
        ax = np.argmax(tmin_ax[rows, b], axis=1)
        nl = np.zeros((k, 3))
        nl[rows, ax] = -np.sign(dl[rows, b, ax])
        n = np.einsum("kij,kj->ki", R[b], nl)
        pos = O + Dirs * np.where(hit, t, 0.0)[:, None]
        return t, pos, n, hit

    def raycast(self, origin, direction, max_dist):
        t, pos, n, hit = self.raycast_many(np.asarray(origin, float)[None], np.asarray(direction, float)[None], max_dist)
        if not hit[0]:
            return None
        return Hit(pos=pos[0], normal=n[0], dist=float(t[0]), box=-1)

    def ground_many(self, X, Z, y_from, depth):
        """Rayos verticales hacia abajo en lote. Devuelve (y, normal_y, hit_mask)."""
        X = np.asarray(X, float)
        k = len(X)
        O = np.stack([X, np.broadcast_to(np.asarray(y_from, float), (k,)), np.asarray(Z, float)], axis=1)
        t, pos, n, hit = self.raycast_many(O, np.array([[0.0, -1.0, 0.0]]), depth)
        return pos[:, 1], n[:, 1], hit

    def ground(self, x, z, y_from, depth):
        """Rayo vertical hacia abajo desde (x, y_from, z)."""
        return self.raycast((x, y_from, z), (0.0, -1.0, 0.0), depth)

    def ceiling(self, x, z, y_from, height):
        return self.raycast((x, y_from, z), (0.0, 1.0, 0.0), height)
