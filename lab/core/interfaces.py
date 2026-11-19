"""Contratos que el núcleo necesita del motor. Mantener mínimos para portar fácil.

Godot:  raycast → PhysicsDirectSpaceState3D.intersect_ray
        sdf/sdf_grad → reemplazar por get_rest_info / collide_shape con esferas
Unreal: raycast → LineTraceSingleByChannel ; esferas → SweepSingleByChannel / OverlapMulti
"""
from typing import Protocol, Optional
import numpy as np


class HitLike(Protocol):
    pos: np.ndarray
    normal: np.ndarray
    dist: float


class WorldQuery(Protocol):
    def raycast(self, origin, direction, max_dist) -> Optional[HitLike]: ...

    def ground(self, x: float, z: float, y_from: float, depth: float) -> Optional[HitLike]: ...

    def ceiling(self, x: float, z: float, y_from: float, height: float) -> Optional[HitLike]: ...

    def sdf(self, points: np.ndarray) -> np.ndarray: ...

    def sdf_grad(self, points: np.ndarray): ...
