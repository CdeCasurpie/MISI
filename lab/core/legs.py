"""GaitEngine + FootPlanner + SwingGenerator.

* Reloj de fases con desfases por marcha (walk / trot / gallop) mezclados por Froude (C5, §5.2).
* Pasos por incomodidad a baja velocidad y en giros (C6, §5.4).
* Pisada tipo Raibert, acotada al disco alcanzable y validada contra el terreno (C7, C8, C20).
* Swing de mínimo jerk con despeje de obstáculos y re-objetivo hasta s = 0.7 (§5.3).
"""
from __future__ import annotations

import math
import numpy as np

from lab.core import mathx as mx
from lab.core.params import Params, CatDesc, LegDesc, G

STANCE, SWING, AIR = "stance", "swing", "air"


class Leg:
    def __init__(self, d: LegDesc, idx: int):
        self.d = d
        self.idx = idx
        self.state = STANCE
        self.foot = np.zeros(3)        # punto de contacto (en la superficie)
        self.normal = mx.UP.copy()
        self.p0 = np.zeros(3)
        self.p1 = np.zeros(3)
        self.s = 0.0
        self.T = 0.2
        self.lift_A = 0.02
        self.cycle = -999
        self.plant_pos = np.zeros(3)
        self.stance_time = 0.0
        self.no_support = False
        self.paw_error = 0.0           # distancia entre la pata resuelta por IK y la pisada (deslizamiento visual)

    def support_y(self):
        if self.state == SWING:
            return mx.lerp(self.p0[1], self.p1[1], mx.minjerk(self.s))
        return self.foot[1]


def _circ_lerp(a, b, t):
    return (a + ((b - a + 0.5) % 1.0 - 0.5) * t) % 1.0


class GaitEngine:
    def __init__(self, desc: CatDesc, p: Params, world, rng_seed=1):
        self.d, self.p, self.w = desc, p, world
        self.legs = [Leg(ld, i) for i, ld in enumerate(desc.legs)]
        self.phi = 0.0
        self.offsets = np.array(p.offsets_walk, float)
        self.duty = p.duty_walk
        self.freq = p.freq_base
        self.w_osc = 0.0
        self.w_trot = 0.0
        self.w_gallop = 0.0
        self.frozen = False            # preparación de salto, sentado…
        self.noise = mx.ValueNoise1D(rng_seed)
        self.t = 0.0
        self.no_support = False
        self.events = []

    # ------------------------------------------------------------------ helpers
    def reset(self, pose):
        for leg in self.legs:
            ideal = self.ideal(leg, pose)
            hit = self.w.ground(ideal[0], ideal[2], ideal[1] + 0.12, 0.5)
            leg.foot = hit.pos.copy() if hit is not None else ideal
            leg.state = STANCE
            leg.plant_pos = leg.foot.copy()

    def r_horizontal(self, leg: Leg, pose, ground_y=None):
        a = pose.anchor(leg.d.anchor)
        jy = a.pos[1] + leg.d.joint_off[1]
        gy = ground_y if ground_y is not None else (a.ground if a.ground is not None else jy - 0.2)
        vert = jy - (gy + leg.d.paw_h)
        R = leg.d.reach * 0.92
        return math.sqrt(max(0.0, R * R - vert * vert))

    def ideal(self, leg: Leg, pose, dt_ahead=0.0, raibert=0.0):
        a = pose.anchor(leg.d.anchor)
        yaw = a.yaw + mx.clamp(a.yaw_rate * dt_ahead, -0.6, 0.6)
        o = a.pos + a.vel * dt_ahead
        q = o + mx.ry(yaw) @ leg.d.neutral + a.vel * raibert
        q[1] = a.ground if a.ground is not None else o[1] - 0.2
        return q

    def joint_xz(self, leg: Leg, pose, dt_ahead=0.0):
        a = pose.anchor(leg.d.anchor)
        yaw = a.yaw + mx.clamp(a.yaw_rate * dt_ahead, -0.6, 0.6)
        o = a.pos + a.vel * dt_ahead
        return o + mx.ry(yaw) @ leg.d.joint_off

    # ---------------------------------------------------------------- planner
    def support(self, x, z, ref_y):
        p = self.p
        top = p.max_step_up + 0.05
        hit = self.w.ground(x, z, ref_y + top, top + 0.30)
        if hit is None or hit.normal[1] < math.cos(math.radians(p.max_slope_deg)):
            return None
        dy = hit.pos[1] - ref_y
        if dy > p.max_step_up + 0.03 or dy < -(p.max_step_down + 0.05):
            return None
        r = p.paw_radius
        good = 0
        for ox, oz in ((r, 0), (-r, 0), (0, r), (0, -r)):
            h2 = self.w.ground(x + ox, z + oz, hit.pos[1] + 0.05, 0.08)
            if h2 is not None and abs(h2.pos[1] - hit.pos[1]) < 0.012:
                good += 1
        if good < 3:
            return None
        return hit

    def plan(self, leg: Leg, pose, t_rem):
        p = self.p
        T_st = self.duty / max(self.freq, 1e-3)
        a = pose.anchor(leg.d.anchor)
        ref_y = a.ground if a.ground is not None else a.pos[1] - 0.2
        want = self.ideal(leg, pose, t_rem, raibert=0.5 * T_st * self.w_osc)
        joint = self.joint_xz(leg, pose, t_rem)
        rh = self.r_horizontal(leg, pose) * 0.9
        # acotar al disco alcanzable (horizontal) de la cadera/hombro
        off = want - joint
        off[1] = 0.0
        dist = np.linalg.norm(off)
        if dist > rh:
            want = joint + off * (rh / dist)
            want[1] = ref_y
        # registro directo: la trasera reutiliza la huella delantera del mismo lado
        if not leg.d.front:
            front = self.legs[leg.idx + 1]
            if front.state == STANCE:
                dd = front.foot - want
                dd[1] = 0
                if np.linalg.norm(dd) < 0.035:
                    hit = self.support(front.foot[0], front.foot[2], ref_y)
                    if hit is not None:
                        return hit
        hit = self.support(want[0], want[2], ref_y)
        if hit is not None:
            return hit
        # búsqueda en anillos, preferentemente hacia atrás (lado seguro)
        fwd = mx.forward(a.yaw)
        best = None
        for r in (0.02, 0.04, 0.06, 0.08, 0.11):
            cands = []
            for k in range(10):
                ang = 2 * math.pi * k / 10
                c = want + np.array([math.cos(ang) * r, 0.0, math.sin(ang) * r])
                o2 = c - joint
                o2[1] = 0
                if np.linalg.norm(o2) > rh * 1.05:
                    continue
                cands.append((float(np.dot(c - want, fwd)), c))
            cands.sort(key=lambda x: -x[0])     # primero los más adelantados de este anillo
            for _, c in cands:
                h = self.support(c[0], c[2], ref_y)
                if h is not None:
                    best = h
                    break
            if best is not None:
                return best
        return None

    # ----------------------------------------------------------------- update
    def update(self, dt, body, pose):
        p = self.p
        self.t += dt
        self.events.clear()
        v = body.speed
        h = self.d.h_pelvis
        fr = v * v / (G * h)
        self.w_trot = mx.smoothstep(p.froude_trot[0], p.froude_trot[1], fr)
        self.w_gallop = mx.smoothstep(p.froude_gallop[0], p.froude_gallop[1], fr)
        tgt = np.array([_circ_lerp(_circ_lerp(a, b, self.w_trot), c, self.w_gallop)
                        for a, b, c in zip(p.offsets_walk, p.offsets_trot, p.offsets_gallop)])
        k = min(1.0, dt * 2.5)
        self.offsets = np.array([_circ_lerp(o, t_, k) for o, t_ in zip(self.offsets, tgt)])
        self.duty = mx.lerp(mx.lerp(p.duty_walk, p.duty_trot, self.w_trot), p.duty_gallop, self.w_gallop)
        f = min(p.freq_max, p.freq_base + p.freq_gain * v)
        # cadencia mínima para que la excursión de stance quepa en el alcance (ver §4 C7)
        rh = min(self.r_horizontal(self.legs[1], pose), self.r_horizontal(self.legs[0], pose))
        if rh > 0.02:
            f = max(f, v * self.duty / (1.6 * rh * 0.85))
        f = min(f, p.freq_max * 1.4)
        f *= 1.0 + p.timing_noise * self.noise(self.t * 0.7)
        self.freq = f
        self.w_osc = 0.0 if self.frozen else mx.smoothstep(0.03, 0.12, v)
        self.phi += f * dt * self.w_osc

        # --------- swings en curso
        for leg in self.legs:
            if leg.state == SWING:
                self._advance_swing(leg, dt, pose)
            elif leg.state == STANCE:
                leg.stance_time += dt

        if self.frozen:
            return
        # --------- solicitudes de despegue
        reqs = []
        for leg in self.legs:
            if leg.state != STANCE:
                continue
            ph = (self.phi + self.offsets[leg.idx])
            local = ph % 1.0
            cyc = math.floor(ph)
            jnt = self.joint_xz(leg, pose)
            dvec = leg.foot - jnt
            dvec[1] = 0
            over = np.linalg.norm(dvec) > self.r_horizontal(leg, pose, leg.foot[1]) * 1.0
            if over and leg.stance_time > 0.05:
                reqs.append((0, -1.0, leg, 0.12))                       # sobre-estirada: paso de emergencia
                continue
            if self.w_osc > 0.5 and local >= self.duty and cyc != leg.cycle:
                rem = (1.0 - local) / f
                if rem > 0.35 * (1 - self.duty) / f:
                    reqs.append((1, local, leg, max(0.09, rem)))
                    continue
            if self.w_osc < 0.95 and leg.stance_time > 0.12:
                ideal = self.ideal(leg, pose)
                e = ideal - leg.foot
                e[1] = 0
                err = float(np.linalg.norm(e))
                if err > p.comfort_threshold:
                    reqs.append((2, -err, leg, p.comfort_swing_time))
        reqs.sort(key=lambda r: (r[0], r[1]))
        for prio, _, leg, T in reqs:
            if not self._allowed(leg, prio):
                continue
            hit = self.plan(leg, pose, T)
            if hit is None:
                leg.no_support = True
                self.no_support = True
                continue
            leg.no_support = False
            self._start_swing(leg, hit, T)
            if prio == 1:
                leg.cycle = math.floor(self.phi + self.offsets[leg.idx])
        self.no_support = any(l.no_support for l in self.legs)

    def _allowed(self, leg, prio):
        swinging = [l for l in self.legs if l.state != STANCE]
        stance_after = 4 - len(swinging) - 1
        if prio == 0:
            return stance_after >= 1
        if self.w_gallop > 0.5:
            min_st = 1
        elif self.w_osc < 0.5:
            min_st = 3
        else:
            min_st = 2
        if stance_after < min_st:
            return False
        if self.w_gallop < 0.5:
            partner = self.legs[leg.idx ^ 1]        # misma lateral (HL↔FL, HR↔FR)
            if partner.state != STANCE:
                return False
        return True

    def _start_swing(self, leg, hit, T):
        leg.state = SWING
        leg.p0 = leg.foot.copy()
        leg.p1 = hit.pos.copy()
        leg.normal = hit.normal.copy()
        leg.s = 0.0
        leg.T = T
        leg.stance_time = 0.0
        self._set_lift(leg)
        self.events.append(("liftoff", leg.d.name))

    def _set_lift(self, leg):
        p = self.p
        H = mx.lerp(mx.lerp(p.swing_height_walk, p.swing_height_trot, self.w_trot), p.swing_height_gallop, self.w_gallop)
        H *= 1.0 + 0.08 * self.noise(self.t * 3.1 + leg.idx * 7.3)
        top = max(leg.p0[1], leg.p1[1])
        # despeje de obstáculos a lo largo del camino
        for t in (0.25, 0.5, 0.75):
            q = leg.p0 + (leg.p1 - leg.p0) * t
            hit = self.w.ground(q[0], q[2], top + 0.25, 0.4)
            if hit is not None:
                top = max(top, hit.pos[1])
        leg.lift_A = top + H - max(leg.p0[1], leg.p1[1])

    def _advance_swing(self, leg, dt, pose):
        leg.s += dt / leg.T
        if leg.s < self.p.retarget_until and not self.frozen:
            hit = self.plan(leg, pose, leg.T * (1.0 - leg.s))
            if hit is not None:
                d = hit.pos - leg.p1
                if np.linalg.norm(d) < 0.08 and (abs(d[1]) < 0.02 or leg.s < 0.25):
                    leg.p1 = hit.pos.copy()
                    leg.normal = hit.normal.copy()
                    self._set_lift(leg)
        if leg.s >= 1.0:
            leg.state = STANCE
            leg.foot = leg.p1.copy()
            leg.plant_pos = leg.foot.copy()
            leg.stance_time = 0.0
            leg.s = 0.0
            self.events.append(("touchdown", leg.d.name))
            return
        s = leg.s
        q = mx.minjerk(s)
        pos = leg.p0 + (leg.p1 - leg.p0) * q
        pos[1] = mx.lerp(leg.p0[1], leg.p1[1], q) + leg.lift_A * mx.bump(s)
        leg.foot = pos

    # ------------------------------------------------------------- saltos
    def set_air(self):
        for leg in self.legs:
            leg.state = AIR
            leg.s = 0.0

    def land(self, pose, delay_hind=0.08):
        for leg in self.legs:
            a = pose.anchor(leg.d.anchor)
            want = self.ideal(leg, pose)
            hit = self.support(want[0], want[2], a.ground if a.ground is not None else want[1])
            if hit is None:
                hit = self.plan(leg, pose, 0.0)
            target = hit.pos.copy() if hit is not None else np.array([want[0], a.ground or want[1], want[2]])
            if leg.d.front or delay_hind <= 0:
                leg.state = STANCE
                leg.foot = target
                leg.plant_pos = target.copy()
                leg.stance_time = 0.0
            else:
                leg.state = SWING
                leg.p0 = leg.foot.copy()
                leg.p1 = target
                leg.s = 0.0
                leg.T = delay_hind
                leg.lift_A = 0.0
