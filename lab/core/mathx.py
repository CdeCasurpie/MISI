"""Utilidades matemáticas sin dependencias de motor (solo numpy).

Convenciones (iguales a Godot y al rig glTF):
  * +Y arriba, el gato mira hacia +Z cuando yaw = 0.
  * +X es la IZQUIERDA del gato (huesos .L tienen x > 0).
  * yaw positivo rota +Z hacia +X (rotación estándar alrededor de +Y).
"""
from __future__ import annotations

import math
import numpy as np

UP = np.array([0.0, 1.0, 0.0])
EPS = 1e-9


def v3(x=0.0, y=0.0, z=0.0) -> np.ndarray:
    return np.array([x, y, z], dtype=float)


def norm(v) -> float:
    return math.sqrt(float(v[0]) ** 2 + float(v[1]) ** 2 + float(v[2]) ** 2)


def normalize(v, fallback=None):
    n = math.sqrt(float(v[0]) ** 2 + float(v[1]) ** 2 + float(v[2]) ** 2)
    if n < 1e-9:
        return np.array(fallback if fallback is not None else (0.0, 0.0, 1.0), dtype=float)
    return v / n


def ry(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def forward(yaw: float) -> np.ndarray:
    return np.array([math.sin(yaw), 0.0, math.cos(yaw)])


def left(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw), 0.0, -math.sin(yaw)])


def yaw_of(v) -> float:
    return math.atan2(v[0], v[2])


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def lerp(a, b, t):
    return a + (b - a) * t


def smoothstep(e0, e1, x):
    t = clamp((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def minjerk(s):
    s = clamp(s, 0.0, 1.0)
    return s * s * s * (10 - 15 * s + 6 * s * s)


def bump(s):
    """Perfil de elevación 0→1→0, máximo en s = 0.5."""
    s = clamp(s, 0.0, 1.0)
    return 16.0 * s * s * (1 - s) * (1 - s)


def smooth_damp(cur, target, vel, smooth_time, dt):
    """Resorte críticamente amortiguado (estable para cualquier dt).

    Funciona con escalares o arrays. Devuelve (nuevo_valor, nueva_velocidad).
    """
    smooth_time = max(1e-4, smooth_time)
    omega = 2.0 / smooth_time
    x = omega * dt
    exp = 1.0 / (1.0 + x + 0.48 * x * x + 0.235 * x * x * x)
    change = cur - target
    temp = (vel + omega * change) * dt
    new_vel = (vel - omega * temp) * exp
    new = target + (change + temp) * exp
    return new, new_vel


def smooth_damp_angle(cur, target, vel, smooth_time, dt):
    target = cur + wrap(target - cur)
    return smooth_damp(cur, target, vel, smooth_time, dt)


def axis_angle(axis, angle) -> np.ndarray:
    a = normalize(axis)
    x, y, z = a
    c, s = math.cos(angle), math.sin(angle)
    C = 1 - c
    return np.array([
        [c + x * x * C, x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def basis(d, s) -> np.ndarray:
    """Base ortonormal [d, s⊥, d×s⊥] (columnas). Aritmética escalar: mucho más rápida que numpy en 3D."""
    dx, dy, dz = float(d[0]), float(d[1]), float(d[2])
    n = math.sqrt(dx * dx + dy * dy + dz * dz) or 1.0
    dx, dy, dz = dx / n, dy / n, dz / n
    sx, sy, sz = float(s[0]), float(s[1]), float(s[2])
    k = sx * dx + sy * dy + sz * dz
    sx, sy, sz = sx - dx * k, sy - dy * k, sz - dz * k
    ns = math.sqrt(sx * sx + sy * sy + sz * sz)
    if ns < 1e-6:
        ax, ay, az = (0.0, 1.0, 0.0) if abs(dy) < 0.9 else (1.0, 0.0, 0.0)
        k = ax * dx + ay * dy + az * dz
        sx, sy, sz = ax - dx * k, ay - dy * k, az - dz * k
        ns = math.sqrt(sx * sx + sy * sy + sz * sz)
    sx, sy, sz = sx / ns, sy / ns, sz / ns
    tx, ty, tz = dy * sz - dz * sy, dz * sx - dx * sz, dx * sy - dy * sx
    return np.array([[dx, sx, tx], [dy, sy, ty], [dz, sz, tz]])


def frame_match(d_rest, s_rest, d_new, s_new) -> np.ndarray:
    """Rotación Q tal que Q·d_rest = d_new y el eje lateral s_rest se alinea a s_new."""
    return basis(d_new, s_new) @ basis(d_rest, s_rest).T


def two_bone_ik(root, target, a, b, pole):
    """IK analítica de 2 segmentos (ley de cosenos).

    Devuelve (medio, final, distancia_pedida, alcanzable).
    `pole` indica hacia dónde se dobla la articulación media.
    """
    v = target - root
    dist = norm(v)
    d = normalize(v, fallback=(0.0, -1.0, 0.0))
    lo, hi = abs(a - b) + 1e-4, a + b - 1e-4
    reachable = lo <= dist <= hi
    dc = clamp(dist, lo, hi)
    cos_r = clamp((a * a + dc * dc - b * b) / (2 * a * dc), -1.0, 1.0)
    sin_r = math.sqrt(max(0.0, 1 - cos_r * cos_r))
    p = pole - d * float(np.dot(pole, d))
    p = normalize(p, fallback=(0.0, 0.0, 1.0))
    mid = root + a * (cos_r * d + sin_r * p)
    end = root + d * dc
    return mid, end, dist, reachable


def mat_to_quat(R) -> np.ndarray:
    """Matriz 3x3 → cuaternión (x, y, z, w)."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quat_to_mat(q) -> np.ndarray:
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ValueNoise1D:
    """Ruido suave determinista (para micro-variaciones de vida)."""

    def __init__(self, seed=0):
        rng = np.random.default_rng(seed)
        self.v = rng.uniform(-1, 1, 256)

    def __call__(self, t):
        i = math.floor(t)
        f = t - i
        a, b = self.v[i & 255], self.v[(i + 1) & 255]
        f = f * f * (3 - 2 * f)
        return a + (b - a) * f
