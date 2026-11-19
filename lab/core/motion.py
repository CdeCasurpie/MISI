"""MotionPlanner: instinto de borde (C10) y planificador de salto balístico (C11)."""
from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np

from lab.core import mathx as mx
from lab.core.params import Params, CatDesc, G


@dataclass
class JumpPlan:
    start: np.ndarray
    end: np.ndarray
    v0: np.ndarray
    T: float
    apex: float
    dy: float
    yaw: float
    kind: str

    def pos_at(self, t):
        return self.start + self.v0 * t + np.array([0.0, -0.5 * G * t * t, 0.0])

    def pitch_at(self, t):
        return body_pitch(self.v0[1] - G * t, math.hypot(self.v0[0], self.v0[2]))


def body_pitch(vy, vh):
    """Cabeceo del cuerpo en vuelo: sigue la dirección de la velocidad (positivo = morro arriba)."""
    return mx.clamp(0.5 * math.atan2(vy, max(vh, 0.3)), -0.55, 0.65)


def supported(world, x, z, ref_y, p: Params):
    top = p.max_step_up + 0.03
    hit = world.ground(x, z, ref_y + top, top + p.max_step_down + 0.02)
    if hit is None:
        return False
    if hit.normal[1] < math.cos(math.radians(p.max_slope_deg)):
        return False
    return hit.pos[1] >= ref_y - p.max_step_down


def edge_speed_limit(world, body, desc: CatDesc, p: Params):
    """Velocidad máxima hacia adelante para que la pata delantera se detenga en el borde.

    Devuelve (limite_o_None, distancia_al_borde_o_None).
    """
    f = mx.forward(body.yaw)
    l = mx.left(body.yaw)
    fl = desc.legs[1]
    paw_line = body.pos + f * (desc.body_half + fl.neutral[2])
    lat = abs(fl.neutral[0])
    ref = body.ground_t
    v = max(body.speed, 0.15)
    s_max = 0.08 + v * v / (2 * p.brake) + 0.06
    s = 0.0
    while s <= s_max:
        c = paw_line + f * s
        for side in (1.0, -1.0):
            q = c + l * lat * side
            if not supported(world, q[0], q[2], ref, p):
                return math.sqrt(2 * p.brake * max(0.0, s - p.edge_margin)) if s > p.edge_margin + 0.003 else 0.0, s
        s += 0.02
    return None, None


def _profile(world, pos, f, ref_y, p, d_max=2.6, step=0.03):
    ds = np.arange(0.05, d_max, step)
    ys, ok = [], []
    top = ref_y + p.jump_max_up + 0.4
    for d in ds:
        q = pos + f * d
        hit = world.ground(q[0], q[2], top, p.jump_max_up + p.jump_max_down + 0.8)
        if hit is None or hit.normal[1] < math.cos(math.radians(p.max_slope_deg)):
            ys.append(np.nan)
        else:
            ys.append(hit.pos[1])
    return ds, np.array(ys)


def plan_jump(world, body, desc: CatDesc, p: Params, heading=None):
    yaw = body.yaw if heading is None else heading
    f = mx.forward(yaw)
    pos = body.pos.copy()
    h0 = pos[1]
    half = desc.body_half
    ds, ys = _profile(world, pos, f, h0, p)
    step = ds[1] - ds[0]
    # primer cambio de terreno por delante de las patas delanteras
    change = None
    for d, y in zip(ds, ys):
        if d < half - 0.02:
            continue
        if np.isnan(y) or abs(y - h0) > 0.06:
            change = d
            break
    if change is None:
        return None
    # candidatos de aterrizaje: ventana plana del largo del cuerpo
    win_lo, win_hi = half + 0.05, half + 0.08
    cands = []
    for D in np.arange(change + half + 0.03, p.jump_max_dist + 0.01, 0.03):
        m = (ds >= D - win_lo) & (ds <= D + win_hi)
        w = ys[m]
        if len(w) < 4 or np.isnan(w).any():
            continue
        if w.max() - w.min() > 0.03:
            continue
        y = float(np.median(w))
        dy = y - h0
        if dy > p.jump_max_up or dy < -p.jump_max_down:
            continue
        # el aterrizaje no debe estar "dentro" de algo más alto justo después
        cands.append((abs(dy) * 2.0 + D * 0.5, D, y, dy))
    if not cands:
        return None
    cands.sort()
    # se permite retroceder un poco al agacharse (los gatos se "cargan" hacia atrás antes de saltar)
    for back in (0.0, 0.06, 0.12):
        start = pos - f * back
        if back > 0:
            q = start - f * half
            hit = world.ground(q[0], q[2], h0 + 0.2, 0.3)
            if hit is None or abs(hit.pos[1] - h0) > 0.02:
                continue
        for _, D, y, dy in cands[:14]:
            plan = _solve(world, body, desc, p, start, f, yaw, D + back, y, dy)
            if plan is not None:
                return plan
    return None


def _solve(world, body, desc, p, pos, f, yaw, D, y, dy):
    end = pos + f * D
    end[1] = y
    horiz = D
    clearance = 0.10 + 0.06 * horiz
    for _ in range(7):
        apex = max(0.0, dy) + clearance
        vy = math.sqrt(2 * G * apex)
        t_up = vy / G
        t_dn = math.sqrt(2 * (apex - dy) / G)
        T = t_up + t_dn
        vh = horiz / T
        v0 = f * vh + np.array([0.0, vy, 0.0])
        if np.linalg.norm(v0) > p.jump_v_max:
            return None
        plan = JumpPlan(start=pos.copy(), end=end, v0=v0, T=T, apex=apex, dy=dy, yaw=yaw,
                        kind="up" if dy > 0.08 else "down" if dy < -0.08 else "gap")
        if _trajectory_clear(world, desc, plan):
            return plan
        clearance += 0.12
    return None


def _trajectory_clear(world, desc, plan, n=40):
    f = mx.forward(plan.yaw)
    for k in range(1, n):
        t = plan.T * k / n
        o = plan.pos_at(t)
        pc = plan.pitch_at(t)
        cp, sp = math.cos(pc), math.sin(pc)
        C = []
        R = []
        for z, h, r in desc.spheres:
            C.append(o + f * (z * cp) + np.array([0.0, h * 0.85 + z * sp, 0.0]))
            R.append(r * 0.92)
        d = world.sdf(np.array(C))
        if (d < np.array(R)).any():
            return False
        # el cuerpo (y sus patas) no pueden quedar por debajo del terreno bajo cadera/pecho
        if k > n // 3:
            for z in (-desc.body_half, desc.body_half):
                q = o + f * z
                hit = world.ground(q[0], q[2], o[1] + 0.6, 0.6 - 0.03)
                if hit is not None and hit.normal[1] > 0.35:
                    return False
    return True
