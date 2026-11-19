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
    return mx.clamp(0.85 * math.atan2(vy, max(vh, 0.3)), -0.8, 0.9)


def supported_many(world, X, Z, ref_y, p: Params):
    top = p.max_step_up + 0.03
    y, ny, hit = world.ground_many(X, Z, ref_y + top, top + p.max_step_down + 0.02)
    return hit & (ny >= math.cos(math.radians(p.max_slope_deg))) & (y >= ref_y - p.max_step_down)


def supported(world, x, z, ref_y, p: Params):
    return bool(supported_many(world, np.array([x]), np.array([z]), ref_y, p)[0])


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
    ss = np.arange(0.0, s_max + 1e-9, 0.02)
    pts = paw_line[None] + f[None] * ss[:, None]
    P = np.vstack([pts + l * lat, pts - l * lat])
    ok = supported_many(world, P[:, 0], P[:, 2], ref, p)
    n = len(ss)
    bad = np.nonzero(~(ok[:n] & ok[n:]))[0]
    if len(bad) == 0:
        return None, None
    s = float(ss[bad[0]])
    lim = math.sqrt(2 * p.brake * max(0.0, s - p.edge_margin)) if s > p.edge_margin + 0.003 else 0.0
    return lim, s


def wall_speed_limit(world, body, desc: CatDesc, p: Params):
    """Frenar ANTES de chocar: espacio libre delante del pecho y la cabeza (como el instinto de borde)."""
    if body.speed < 0.05:
        return None
    f = mx.forward(body.yaw)
    C, R = body.sphere_centers()
    sel = [2, 3]                                   # pecho y cabeza
    s_max = 0.04 + body.speed * body.speed / (2 * p.brake) + 0.05
    ss = np.arange(0.0, s_max + 1e-9, 0.02)
    P = np.vstack([C[i][None] + f[None] * ss[:, None] for i in sel])
    d, n = world.sdf_grad(P)
    rr = np.concatenate([np.full(len(ss), R[i]) for i in sel])
    # solo cuentan caras que se oponen al avance (no rozar una pared lateral)
    blocking = (d < rr + 0.004) & ((n @ f) < -0.5)
    hit = blocking.reshape(len(sel), len(ss)).any(axis=0)
    if not hit.any():
        return None
    s = float(ss[np.argmax(hit)])
    return math.sqrt(2 * p.brake * max(0.0, s - 0.004))


def _profile(world, pos, f, ref_y, p, d_max=2.6, step=0.03):
    ds = np.arange(0.05, d_max, step)
    Q = pos[None] + f[None] * ds[:, None]
    top = ref_y + p.jump_max_up + 0.4
    y, ny, hit = world.ground_many(Q[:, 0], Q[:, 2], top, p.jump_max_up + p.jump_max_down + 0.8)
    ok = hit & (ny >= math.cos(math.radians(p.max_slope_deg)))
    return ds, np.where(ok, y, np.nan)


def plan_jump(world, body, desc: CatDesc, p: Params, heading=None, quick=False):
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
    n_c, backs, iters = (5, (0.0, 0.08), 8) if quick else (10, (0.0, 0.06, 0.12), 10)
    # candidatos repartidos a lo largo del rango (no solo los más cercanos)
    cands.sort(key=lambda c: c[1])
    spread, last = [], -9.0
    for c in cands:
        if c[1] - last >= 0.07:
            spread.append(c)
            last = c[1]
    if len(spread) > n_c:
        idx = np.linspace(0, len(spread) - 1, n_c).round().astype(int)
        spread = [spread[i] for i in idx]
    for back in backs:
        start = pos - f * back
        if back > 0:
            q = start - f * half
            hit = world.ground(q[0], q[2], h0 + 0.2, 0.3)
            if hit is None or abs(hit.pos[1] - h0) > 0.02:
                continue
        best, best_cost = None, 1e9
        for _, D, y, dy in spread:
            plan = _solve(world, body, desc, p, start, f, yaw, D + back, y, dy, iters)
            if plan is None:
                continue
            rise = plan.apex - max(0.0, dy)
            # preferir: mismo nivel, poca elevación inútil, distancia moderada
            cost = 2.0 * abs(dy) + 3.0 * rise + 0.4 * D
            if cost < best_cost:
                best, best_cost = plan, cost
        if best is not None:
            return best
    return None


def _solve(world, body, desc, p, pos, f, yaw, D, y, dy, iters=10):
    end = pos + f * D
    end[1] = y
    horiz = D
    # forma según el tipo: bajar = casi sin subir; hueco = arco bajo; subir = justo por encima del borde
    if dy < -0.08:
        clearance, step = 0.015 + 0.015 * horiz, 0.04
    elif dy > 0.08:
        clearance, step = 0.07 + 0.03 * horiz, 0.06
    else:
        clearance, step = 0.05 + 0.04 * horiz, 0.05
    for _ in range(iters):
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
        clearance += step
    return None


def _trajectory_clear(world, desc, plan, n=30):
    f = mx.forward(plan.yaw)
    ts = plan.T * np.arange(1, n) / n
    C, R = [], []
    for t in ts:
        o = plan.pos_at(t)
        pc = plan.pitch_at(t)
        cp, sp = math.cos(pc), math.sin(pc)
        for z, h, r in desc.spheres:
            C.append(o + f * (z * cp) + np.array([0.0, h * 0.85 + z * sp, 0.0]))
            R.append(r * 0.92)
    d = world.sdf(np.array(C))
    if (d < np.array(R)).any():
        return False
    # el cuerpo (y sus patas) no pueden quedar por debajo del terreno bajo cadera/pecho
    late = [t for k, t in enumerate(ts, 1) if k > n // 3]
    Q, Y = [], []
    for t in late:
        o = plan.pos_at(t)
        for z in (-desc.body_half, desc.body_half):
            Q.append(o + f * z)
            Y.append(o[1])
    Q = np.array(Q)
    Y = np.array(Y)
    y, ny, hit = world.ground_many(Q[:, 0], Q[:, 2], Y + 0.6, 0.6 - 0.03)
    return not (hit & (ny > 0.35)).any()
