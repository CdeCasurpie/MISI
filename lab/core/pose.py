"""PoseSolver: torso de dos masas (C17), altura según apoyos (C4, C19), columna, IK analítica (C18),
cabeza estabilizada que anticipa, cola con inercia. Produce la pose del esqueleto REAL del .glb.
"""
from __future__ import annotations

import math
import numpy as np

from lab.core import mathx as mx
from lab.core.params import Params, CatDesc, G
from lab.core.skeleton import SkeletonDesc, forward_kinematics
from lab.core.legs import STANCE, SWING, AIR
from lab.core.motion import body_pitch

X = np.array([1.0, 0.0, 0.0])


class Anchor:
    def __init__(self):
        self.pos = np.zeros(3)     # xz mundo + y = altura del ancla
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.vel = np.zeros(3)
        self.y_v = 0.0
        self.ground = 0.0


class PoseSolver:
    def __init__(self, desc: CatDesc, p: Params, sk: SkeletonDesc, world):
        self.d, self.p, self.sk, self.w = desc, p, sk, world
        self.pelvis = Anchor()
        self.thorax = Anchor()
        self.t = 0.0
        self.head_yaw = 0.0
        self.head_pitch = 0.0
        self._hy_v = 0.0
        self._hp_v = 0.0
        self.arch = -1.0           # -1 = leve hundimiento (reposo), +1 = lomo arqueado
        self._arch_v = 0.0
        self.noise = mx.ValueNoise1D(7)
        # cola: partículas = cabezas de huesos tail.* + punta
        tb = desc.tail_bones
        self.tail_rest = np.array([sk.head(b) for b in tb] + [sk.head(tb[-1]) + (sk.head(tb[-1]) - sk.head(tb[-2])) * 0.5])
        self.tail_len = np.linalg.norm(np.diff(self.tail_rest, axis=0), axis=1)
        self.tail_x = None
        self.tail_prev = None
        self.reach_violations = 0
        # direcciones de reposo
        H = sk.head
        sp = [H(b) for b in desc.spine_bones] + [H("spine.004")]
        self.spine_rest_pts = np.array(sp)
        seg = np.linalg.norm(np.diff(self.spine_rest_pts, axis=0), axis=1)
        self.spine_frac = np.concatenate([[0], np.cumsum(seg)]) / seg.sum()

    # ------------------------------------------------------------- anclas
    def anchor(self, name):
        return self.pelvis if name == "pelvis" else self.thorax

    def reset(self, body):
        f = mx.forward(body.yaw)
        h = self.d.body_half
        for a, s, hh in ((self.thorax, 1.0, self.d.h_thorax), (self.pelvis, -1.0, self.d.h_pelvis)):
            a.pos = body.pos + f * h * s
            a.pos[1] = body.pos[1] + hh
            a.yaw = body.yaw
            a.vel[:] = 0
            a.ground = body.pos[1]
        self.head_yaw = body.yaw
        self.tail_x = None

    def update_xz(self, dt, body):
        """Paso 1 (antes de las patas): posición horizontal de las anclas."""
        f = mx.forward(body.yaw)
        h = self.d.body_half
        # posiciones previas SIN el balanceo lateral visual (si no, su reinicio parece velocidad lateral)
        t_old = self.thorax.pos - mx.left(self.thorax.yaw) * getattr(self, "shift_t", 0.0)
        p_old = self.pelvis.pos - mx.left(self.pelvis.yaw) * getattr(self, "shift_p", 0.0)
        if not body.grounded:
            # en el aire el cuerpo se alinea con la TANGENTE de la trayectoria (cabeza y cuerpo la siguen)
            pc = body_pitch(body.vel[1], math.hypot(body.vel[0], body.vel[2]))
            hc = h * math.cos(pc)
            for a, sgn in ((self.thorax, 1.0), (self.pelvis, -1.0)):
                a.pos[0] = body.pos[0] + f[0] * hc * sgn
                a.pos[2] = body.pos[2] + f[2] * hc * sgn
                a.yaw = body.yaw
                a.yaw_rate = 0.0
            for a, old in ((self.thorax, t_old), (self.pelvis, p_old)):
                a.vel = (a.pos - old) / dt
                a.vel[1] = 0
            return
        self.thorax.pos[0] = body.pos[0] + f[0] * h
        self.thorax.pos[2] = body.pos[2] + f[2] * h
        # el tórax entra primero en la curva (al caminar en arco; girando en el sitio, poco)
        lead = mx.clamp(0.16 * body.yaw_rate, -0.3, 0.3) * (0.35 + 0.65 * mx.smoothstep(0.1, 0.45, body.speed))
        self._lead = getattr(self, '_lead', 0.0) + (lead - getattr(self, '_lead', 0.0)) * min(1.0, dt * 8)
        self.thorax.yaw = body.yaw                                # (el adelanto es solo visual: ver build)
        self.thorax.yaw_rate = body.yaw_rate
        # pelvis como "remolque" del tórax: las traseras siguen el camino de las delanteras
        tx = self.thorax.pos.copy()
        tx[1] = 0
        px = p_old.copy()                 # sin el balanceo visual
        px[1] = 0
        dvec = tx - px
        dl = np.linalg.norm(dvec)
        dirv = dvec / dl if dl > 1e-6 else f
        # limitar la flexión lateral a ±25°
        yaw_p = mx.yaw_of(dirv)
        dyaw = mx.clamp(mx.wrap(yaw_p - body.yaw), -0.45, 0.45)
        yaw_p = body.yaw + dyaw
        # distancia horizontal tal que la cuerda 3D pelvis–tórax conserve su largo (escalones, rampas)
        dy = self.thorax.pos[1] - self.pelvis.pos[1]
        Dh = math.sqrt(max((2 * h) ** 2 - dy * dy, (1.2 * h) ** 2))
        Dh *= 1.0 + getattr(self, "flex", 0.0)       # galope: flexión/extensión de la columna
        newp = tx - mx.forward(yaw_p) * Dh
        old_yaw = self.pelvis.yaw
        self.pelvis.pos[0], self.pelvis.pos[2] = newp[0], newp[2]
        self.pelvis.yaw = yaw_p
        self.pelvis.yaw_rate = mx.wrap(yaw_p - old_yaw) / dt if dt > 0 else 0.0
        for a, old in ((self.thorax, t_old), (self.pelvis, p_old)):
            v = (a.pos - old) / dt
            v[1] = 0
            if np.linalg.norm(v) < 8:
                a.vel = a.vel + (v - a.vel) * min(1.0, dt * 25)
        if body.grounded:
            self.pelvis.ground = body.ground_p
            self.thorax.ground = body.ground_t

    def update_heights(self, dt, body, gait, brain):
        """Paso 2 (después de las patas): alturas por apoyos + recorte por alcance."""
        self.t += dt
        legs = gait.legs
        sit = brain.sit_w
        for a, front, hnom in ((self.pelvis, False, self.d.h_pelvis), (self.thorax, True, self.d.h_thorax)):
            pair = [l for l in legs if l.d.front == front]
            if body.grounded and all(l.state != AIR for l in pair):
                sup = float(np.mean([l.support_y() for l in pair]))
                c = 0.55 + 0.45 * body.crouch if body.crouch < 1.0 else 1.0   # igual que las esferas
                c *= 1.0 - 0.06 * gait.w_trot - 0.04 * gait.w_gallop          # al correr va más bajo y estirado
                if front:
                    target = sup + hnom * (c * (1 - sit) + 1.04 * sit)
                else:
                    target = sup + hnom * (c * (1 - sit) + 0.62 * sit)
                # bamboleo de péndulo invertido: la cintura baja cuando una de sus patas está en el aire
                # (dos subidas/bajadas por zancada, ~1–1.5 cm al paso, algo más al trotar)
                amp = (0.011 * (1 - gait.w_trot) + 0.016 * gait.w_trot) * gait.w_osc + 0.004 * (1 - gait.w_osc)
                for l in pair:
                    if l.state == SWING:
                        target -= amp * mx.bump(l.s)
                # respiración
                target += 0.0018 * math.sin(2 * math.pi * 0.35 * self.t) * (1.0 - gait.w_osc)
                if gait.w_gallop > 0:
                    target += 0.008 * gait.w_gallop * math.sin(2 * math.pi * gait.phi + (0 if front else math.pi))
                    # fase de vuelo: sin patas apoyadas el cuerpo se eleva (rebote)
                    n_st = sum(1 for l in legs if l.state == STANCE)
                    target += 0.03 * gait.w_gallop * (1.0 if n_st == 0 else 0.35 if n_st == 1 else 0.0)
                # cota por alcance de las patas apoyadas: se aplica al OBJETIVO (suave) y,
                # solo si hace falta, como recorte duro (nunca sobre-estirar)
                cap = None          # cota dura (patas apoyadas)
                soft = None         # cota anticipada (incluye patas a punto de aterrizar)
                R_ = self.p.reach_margin
                jy_off = None
                for l in pair:
                    if l.state == STANCE:
                        paw, w_ = l.foot + mx.UP * l.d.paw_h, 1.0
                    elif l.state == SWING:
                        paw, w_ = l.p1 + mx.UP * l.d.paw_h, mx.smoothstep(0.0, 0.7, l.s)
                    else:
                        continue
                    a_fut = a.pos + a.vel * (0.0 if l.state == STANCE else (1 - l.s) * l.T)
                    j = a_fut + mx.ry(a.yaw) @ l.d.joint_off
                    hd = math.hypot(j[0] - paw[0], j[2] - paw[2])
                    R = l.d.reach * R_
                    allowed = paw[1] + math.sqrt(max(R * R - hd * hd, 0.0)) - l.d.joint_off[1]
                    lim = allowed + (1.0 - w_) * 0.06
                    soft = lim if soft is None else min(soft, lim)
                    if l.state == STANCE:
                        cap = allowed if cap is None else min(cap, allowed)
                if soft is not None:
                    target = min(target, soft - 0.006)
                a.pos[1], a.y_v = mx.smooth_damp(a.pos[1], target, a.y_v, self.p.height_smooth, dt)
                if cap is not None and a.pos[1] > cap + 0.004:
                    # corregir en varios ticks (dentro del margen de alcance del 3 %), no de golpe
                    ex = a.pos[1] - (cap + 0.004)
                    a.pos[1] -= ex if ex > 0.012 else max(min(ex, 0.0015), ex * 0.5)
                    a.y_v = min(a.y_v, 0.0)
            else:
                # en el aire: altura balística del cuerpo, cabeceo según la velocidad vertical
                vy = body.vel[1] if not body.grounded else 0.0
                tilt = self.d.body_half * math.sin(body_pitch(vy, math.hypot(body.vel[0], body.vel[2])))
                target = body.pos[1] + hnom * 0.92 + (tilt if front else -tilt)
                if not front and getattr(body, "air_t", 1.0) < 0.15:
                    # impulso: la cadera arranca baja (las traseras aún se están extendiendo)
                    target = min(target, a.pos[1] + 0.02)
                a.pos[1], a.y_v = mx.smooth_damp(a.pos[1], target, a.y_v, 0.025, dt)
        # columna: no estirar más allá de su largo
        c = self.thorax.pos - self.pelvis.pos
        L = self.d.spine_len * self.p.spine_max_stretch
        n = np.linalg.norm(c)
        if n > L:
            # solo vertical: el xz lo gobierna el "remolque" (evita oscilar entre ambos)
            hz = math.hypot(c[0], c[2])
            need = math.sqrt(max(L * L - hz * hz, 0.0))
            if abs(c[1]) > need:
                self.pelvis.pos[1] = self.thorax.pos[1] - math.copysign(need, c[1])
        # arqueo del lomo (+ flexión rítmica al galopar)
        arch_t = brain.arch
        self.flex = 0.0
        if body.grounded and gait.w_gallop > 0:
            ph = math.sin(2 * math.pi * gait.phi)
            self.flex = 0.03 * gait.w_gallop * -ph      # solo leve compresión/extensión, sin arquear
        self.arch, self._arch_v = mx.smooth_damp(self.arch, arch_t, self._arch_v, 0.08, dt)
        # torso vivo: cada cintura rola hacia la pata en el aire y carga el peso hacia las apoyadas
        for name, pair_front in (("p", False), ("t", True)):
            r_t, sh_t = 0.0, 0.0
            if body.grounded:
                for l in legs:
                    if l.d.front == pair_front and l.state == SWING:
                        b_ = mx.bump(l.s)
                        r_t -= l.d.side * b_          # baja el lado que vuela
                        sh_t -= l.d.side * b_         # el peso se va al lado contrario
            k_roll = (0.075 if not pair_front else 0.055) * (1 - 0.5 * gait.w_gallop)
            k_sh = 0.007 * (1 - 0.6 * gait.w_trot)
            r_old = getattr(self, "roll_" + name, 0.0)
            setattr(self, "roll_" + name, r_old + (r_t * k_roll - r_old) * min(1.0, dt * 16))
            a_ = self.pelvis if name == "p" else self.thorax
            s_old = getattr(self, "shift_" + name, 0.0)
            s_new = s_old + (sh_t * k_sh - s_old) * min(1.0, dt * 12)
            setattr(self, "shift_" + name, s_new)
            a_.pos += mx.left(a_.yaw) * s_new
        # cabeceo del cuello sincronizado con los pasos delanteros (sutil)
        nod = 0.0
        if body.grounded:
            for l in legs:
                if l.d.front and l.state == SWING:
                    nod += mx.bump(l.s)
            nod = (nod - 0.35) * 0.07 * gait.w_osc * (1 - 0.6 * gait.w_gallop)
        self.nod = getattr(self, "nod", 0.0) + (nod - getattr(self, "nod", 0.0)) * min(1.0, dt * 14)
        self.sway = 0.035 * math.sin(2 * math.pi * gait.phi) * gait.w_osc * (1 - gait.w_trot)
        # inercia del cuello: si el tórax sube, la cabeza "se queda atrás" un instante y luego lo sigue
        ty = self.thorax.pos[1]
        vy = (ty - getattr(self, "_ty_prev", ty)) / dt if dt > 0 else 0.0
        self._ty_prev = ty
        self._tvy = getattr(self, "_tvy", 0.0) + (vy - getattr(self, "_tvy", 0.0)) * min(1.0, dt * 10)
        self.follow = mx.clamp(0.9 * self._tvy, -0.15, 0.15) if body.grounded else 0.0

    def update_secondary(self, dt, body, gait, brain):
        # ---- cabeza: anticipa el giro y estabiliza
        tgt_yaw = brain.look_yaw if brain.look_yaw is not None else body.yaw
        tgt_yaw += 0.25 * self.noise(self.t * 0.23) * (1.0 - gait.w_osc) * (1.0 - brain.focus)
        rel = mx.clamp(mx.wrap(tgt_yaw - self.thorax.yaw), -1.1, 1.1)
        tgt_yaw = self.thorax.yaw + rel
        self.head_yaw, self._hy_v = mx.smooth_damp_angle(self.head_yaw, tgt_yaw, self._hy_v, self.p.head_smooth, dt)
        tp = brain.look_pitch + 0.08 * self.noise(self.t * 0.31 + 50) * (1.0 - brain.focus)
        self.head_pitch, self._hp_v = mx.smooth_damp(self.head_pitch, tp, self._hp_v, self.p.head_smooth * 1.4, dt)
        # ---- cola
        self._update_tail(dt, body, gait, brain)

    # ---------------------------------------------------------------- cola
    def _pelvis_Q(self):
        return mx.ry(self.pelvis.yaw)

    def _update_tail(self, dt, body, gait, brain):
        Qp = self._pelvis_Q()
        root_rest = self.tail_rest[0]
        root = self.pelvis.pos.copy()
        left = mx.left(self.pelvis.yaw)
        lift = mx.axis_angle(X, brain.tail_raise)        # en marco de reposo: +ángulo levanta la cola
        targets = []
        for k, r in enumerate(self.tail_rest):
            off = lift @ (r - root_rest)
            # curva en "?" en la punta
            targets.append(root + Qp @ off)
        targets = np.array(targets)
        sway = 0.03 * self.noise(self.t * 0.6 + 3) + 0.02 * math.sin(self.t * 1.7)
        for k in range(len(targets)):
            targets[k] += left * sway * (k / len(targets)) ** 1.5
        if self.tail_x is None:
            self.tail_x = targets.copy()
            self.tail_prev = targets.copy()
        x, xp = self.tail_x, self.tail_prev
        k_st = self.p.tail_stiffness
        new = x + (x - xp) * self.p.tail_damping + (targets - x) * min(1.0, k_st * dt * dt * 60)
        new[:, 1] -= 0.3 * dt * dt * 60 * 0.05
        new[0] = root
        for _ in range(3):
            for k in range(1, len(new)):
                dvec = new[k] - new[k - 1]
                l = np.linalg.norm(dvec)
                if l > 1e-6:
                    new[k] = new[k - 1] + dvec / l * self.tail_len[k - 1]
        g = self.pelvis.ground if self.pelvis.ground is not None else body.pos[1]
        new[:, 1] = np.maximum(new[:, 1], g + 0.006)
        self.tail_prev = x
        self.tail_x = new

    # -------------------------------------------------------------- columna
    def spine_points(self):
        P0, P4 = self.pelvis.pos, self.thorax.pos
        chord = P4 - P0
        c = np.linalg.norm(chord)
        L = self.d.spine_len
        cd = chord / c
        up = mx.UP - cd * float(np.dot(mx.UP, cd))
        up = mx.normalize(up, (0, 1, 0))
        bend = mx.wrap(self.thorax.yaw + getattr(self, '_lead', 0.0) - self.pelvis.yaw)
        lat = mx.left(self.pelvis.yaw + 0.5 * bend)
        lateral = -lat * bend * c * 0.42
        mid = 0.5 * (P0 + P4)
        sign = mx.clamp(self.arch, -1.0, 1.0)
        ts = np.linspace(0, 1, 25)

        def curve(hh):
            M = mid + up * hh * (1 if sign >= 0 else -1) + lateral
            pts = ((1 - ts) ** 2)[:, None] * P0 + (2 * (1 - ts) * ts)[:, None] * M + (ts ** 2)[:, None] * P4
            return pts

        def length(pts):
            return np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()

        if length(curve(0.0)) >= L:
            pts = curve(0.0)
        else:
            lo, hi = 0.0, L
            for _ in range(22):
                mid_h = 0.5 * (lo + hi)
                if length(curve(mid_h)) < L:
                    lo = mid_h
                else:
                    hi = mid_h
            pts = curve(lo)
        seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        cum = np.concatenate([[0], np.cumsum(seg)])
        cum /= cum[-1]
        out = []
        for fr in self.spine_frac:
            k = int(np.searchsorted(cum, fr, side="right") - 1)
            k = min(max(k, 0), len(pts) - 2)
            u = (fr - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
            out.append(pts[k] + (pts[k + 1] - pts[k]) * u)
        return np.array(out)

    # ------------------------------------------------------------ esqueleto
    def build(self, gait, brain=None):
        sk, d = self.sk, self.d
        I = sk.index
        Q = {}
        sp = self.spine_points()
        n = len(d.spine_bones)
        rp, rt = getattr(self, "roll_p", 0.0), getattr(self, "roll_t", 0.0)

        def lat(yaw, roll):
            return mx.left(yaw) * math.cos(roll) + mx.UP * math.sin(roll)

        for k, b in enumerate(d.spine_bones):
            u = k / (n - 1)
            yaw_k = self.pelvis.yaw + mx.wrap(self.thorax.yaw + getattr(self, '_lead', 0.0) - self.pelvis.yaw) * (k / n)
            rest_dir = self.spine_rest_pts[k + 1] - self.spine_rest_pts[k]
            Q[I[b]] = mx.frame_match(rest_dir, X, sp[k + 1] - sp[k], lat(yaw_k, rp + (rt - rp) * u))
        # tórax: pitch de la última vértebra
        last = sp[-1] - sp[-2]
        t_pitch = -math.atan2(last[1], math.hypot(last[0], last[2])) - (-math.atan2(
            self.spine_rest_pts[-1][1] - self.spine_rest_pts[-2][1],
            self.spine_rest_pts[-1][2] - self.spine_rest_pts[-2][2]))
        # cuello y cabeza
        nod, sway = getattr(self, "nod", 0.0), getattr(self, "sway", 0.0)
        fol = getattr(self, "follow", 0.0)
        # el cuello sigue al torso (inclinación + sube/baja) con inercia; la cabeza solo se estabiliza en parte
        Qh = mx.ry(self.head_yaw + sway * 0.5) @ mx.axis_angle(X, self.head_pitch + 0.45 * t_pitch + 0.5 * nod + 0.6 * fol)
        ty_ = self.thorax.yaw + getattr(self, '_lead', 0.0)
        neck_yaw = ty_ + 0.5 * mx.wrap(self.head_yaw - ty_) + sway
        Qneck = mx.ry(neck_yaw) @ mx.axis_angle(X, 0.85 * t_pitch + 0.4 * self.head_pitch + nod + fol)
        Q[I["spine.004"]] = Qneck
        Q[I["spine.005"]] = Qh
        Q[I["spine.006"]] = Qh
        # escápulas: rotación proporcional al ángulo sagital de la pata
        Qt3 = Q[I["spine.003"]]
        left_t = mx.left(self.thorax.yaw)
        fwd_t = mx.forward(self.thorax.yaw)
        for leg in gait.legs:
            if leg.d.front:
                j = self.thorax.pos + mx.ry(self.thorax.yaw) @ leg.d.joint_off
                paw = leg.foot + mx.UP * leg.d.paw_h
                th = math.atan2(float(np.dot(paw - j, fwd_t)), max(1e-3, j[1] - paw[1]))
                Q[I[leg.d.bones[0]]] = mx.axis_angle(left_t, -0.6 * th) @ Qt3   # la escápula acompaña a la pata
        pos_root = sp[0]
        Gt, GR = forward_kinematics(sk, Q, pos_root)
        # ---- patas
        self.reach_violations = 0
        left_p = mx.left(self.pelvis.yaw)
        fwd_p = mx.forward(self.pelvis.yaw)
        H = sk.head
        for leg in gait.legs:
            paw = leg.foot + mx.UP * leg.d.paw_h
            if leg.d.front:
                sh_b, up_b, fo_b, ha_b, to_b = leg.d.bones
                S = Gt[I[up_b]]
                A, B, C = leg.d.lengths
                curl = (1.1 + 0.5 * gait.w_trot) * mx.bump(leg.s) if leg.state == SWING else (0.6 if leg.state == AIR else 0.0)
                woff = mx.axis_angle(left_t, -curl) @ (mx.ry(self.thorax.yaw) @ d.wrist_off_front)
                W = paw + woff
                pole = -fwd_t + left_t * leg.d.side * 0.15
                E, W2, dist, ok = mx.two_bone_ik(S, W, A, B, pole)
                if not ok and dist > A + B and leg.state == STANCE:
                    self.reach_violations += 1
                P2 = W2 + (paw - W)
                leg.paw_error = float(np.linalg.norm(P2 - paw))
                Q[I[up_b]] = mx.frame_match(H(fo_b) - H(up_b), X, E - S, left_t)
                Q[I[fo_b]] = mx.frame_match(H(ha_b) - H(fo_b), X, W2 - E, left_t)
                Q[I[ha_b]] = mx.frame_match(H(to_b) - H(ha_b), X, P2 - W2, left_t)
                Q[I[to_b]] = mx.ry(self.thorax.yaw) @ mx.axis_angle(X, curl * 0.8)
            else:
                th_b, sh_b, ft_b, to_b = leg.d.bones
                Hj = Gt[I[th_b]]
                L1, L2, L3 = leg.d.lengths
                pole = fwd_p + left_p * leg.d.side * 0.1
                M, P2, dist, ok = mx.two_bone_ik(Hj, paw, L1 + L3, L2, pole)
                if not ok and dist > L1 + L2 + L3 and leg.state == STANCE:
                    self.reach_violations += 1
                d1 = (M - Hj) / (L1 + L3)
                K = Hj + d1 * L1
                Ak = K + (P2 - M)       # tobillo real: K + L2·d2
                leg.paw_error = float(np.linalg.norm(P2 - paw))
                Q[I[th_b]] = mx.frame_match(H(sh_b) - H(th_b), X, K - Hj, left_p)
                Q[I[sh_b]] = mx.frame_match(H(ft_b) - H(sh_b), X, Ak - K, left_p)
                Q[I[ft_b]] = mx.frame_match(H(to_b) - H(ft_b), X, P2 - Ak, left_p)
                curl = 0.7 * mx.bump(leg.s) if leg.state == SWING else (0.5 if leg.state == AIR else 0.0)
                Q[I[to_b]] = mx.ry(self.pelvis.yaw) @ mx.axis_angle(X, curl)
        # ---- cola
        if self.tail_x is not None:
            tb = d.tail_bones
            for k, b in enumerate(tb):
                rest_dir = self.tail_rest[k + 1] - self.tail_rest[k]
                Q[I[b]] = mx.frame_match(rest_dir, X, self.tail_x[k + 1] - self.tail_x[k], left_p)
        Gt, GR = forward_kinematics(sk, Q, pos_root)
        return Gt, GR
