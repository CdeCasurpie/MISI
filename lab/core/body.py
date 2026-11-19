"""BodyController: el cuerpo manda (C3). Esferas cinemáticas + collide&slide + gravedad.

pos = punto de referencia en el SUELO bajo el centro del cuerpo (pos.y = altura de suelo).
La altura visual del cuerpo la decide PoseSolver a partir de los apoyos (C4).
"""
from __future__ import annotations

import math
import numpy as np

from lab.core import mathx as mx
from lab.core.params import Params, CatDesc, G


class BodyController:
    def __init__(self, desc: CatDesc, p: Params, world):
        self.d, self.p, self.w = desc, p, world
        self.pos = np.zeros(3)
        self.vel = np.zeros(3)
        self.speed = 0.0              # velocidad hacia adelante (escalar, >= 0)
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.grounded = True
        self.ground_p = 0.0           # altura de suelo bajo la cadera
        self.ground_t = 0.0           # altura de suelo bajo el pecho
        self.crouch = 1.0             # escala de alturas (1 = de pie)
        self._crouch_v = 0.0
        self._y_v = 0.0
        self.jump = None              # plan de salto activo
        self.events = []
        self.last_push = 0.0

    # ------------------------------------------------------------------ util
    def teleport(self, pos, yaw):
        self.pos = np.array(pos, float)
        self.vel[:] = 0
        self.speed = 0.0
        self.yaw = yaw
        self.yaw_rate = 0.0
        self.grounded = True
        self.ground_p = self.ground_t = self.pos[1]
        self.jump = None

    def sphere_centers(self, pos=None, yaw=None, crouch=None, ground_p=None, ground_t=None):
        pos = self.pos if pos is None else pos
        yaw = self.yaw if yaw is None else yaw
        c = self.crouch if crouch is None else crouch
        gp = self.ground_p if ground_p is None else ground_p
        gt = self.ground_t if ground_t is None else ground_t
        f = mx.forward(yaw)
        out = []
        for z, h, r in self.d.spheres:
            t = mx.clamp(0.5 + z / (2 * self.d.body_half), 0.0, 1.0)
            gy = gp + (gt - gp) * t if self.grounded else pos[1]
            hh = h * (0.55 + 0.45 * c) if c < 1.0 else h
            out.append(np.array([pos[0] + f[0] * z, gy + hh, pos[2] + f[2] * z]))
        return np.array(out), np.array([s[2] for s in self.d.spheres])

    def ground_probe(self, x, z, y_ref):
        top = self.p.max_step_up + 0.03
        hit = self.w.ground(x, z, y_ref + top, top + self.p.max_step_down + 0.06)
        if hit is None or hit.normal[1] < 0.35:
            return None
        return hit

    def ceiling_crouch(self, look_ahead=0.15):
        """Mayor agachado c ∈ [0.25, 1] que evita techos/vigas por delante (C9/P19).

        Se prueban las esferas del cuerpo adelantadas `look_ahead`. Solo cuentan contactos con
        caras no transitables (normal.y < 0.3). Si ningún c los elimina, es una pared → c = 1
        (la pared la resuelve el collide&slide, no el agachado).
        """
        f = mx.forward(self.yaw)
        cs = (1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.25)
        for c in cs:
            C0, R = self.sphere_centers(crouch=c)
            C = np.vstack([C0, C0 + f * look_ahead])
            RR = np.concatenate([R, R])
            d, n = self.w.sdf_grad(C)
            bad = (d < RR + 0.004) & (n[:, 1] < 0.3)
            if not bad.any():
                return c
        return 1.0

    # ---------------------------------------------------------------- update
    def update(self, dt, speed_des, heading_des, crouch_target, speed_limit=None, accel=None):
        self.events.clear()
        crouch_target = min(crouch_target, self.ceiling_crouch())
        self.crouch, self._crouch_v = mx.smooth_damp(self.crouch, crouch_target, self._crouch_v, 0.12, dt)
        if self.jump is not None or not self.grounded:
            self._update_air(dt)
        else:
            self._update_ground(dt, speed_des, heading_des, speed_limit, accel)

    def _update_ground(self, dt, speed_des, heading_des, speed_limit, accel):
        p = self.p
        # ---- giro (aceleración angular limitada; en reposo los pies se reacomodan con pasos)
        if heading_des is not None and speed_des > 1e-3:
            err = mx.wrap(heading_des - self.yaw)
            wmax = mx.lerp(p.yaw_rate_max, p.yaw_rate_run, mx.clamp(self.speed / p.speed_run, 0, 1))
            target_rate = mx.clamp(err * 6.0, -wmax, wmax)
        else:
            err = 0.0
            target_rate = 0.0
        dr = mx.clamp(target_rate - self.yaw_rate, -p.yaw_accel * dt, p.yaw_accel * dt)
        self.yaw_rate += dr
        new_yaw = self.yaw + self.yaw_rate * dt
        # ---- velocidad (no hay movimiento lateral: el gato no hace strafe)
        align = max(0.0, math.cos(err)) ** 3 if heading_des is not None else 0.0
        target = speed_des * align
        if speed_limit is not None:
            target = min(target, speed_limit)
        a = accel if accel is not None else p.accel
        if target < self.speed:
            self.speed = max(target, self.speed - p.brake * dt)
        else:
            self.speed = min(target, self.speed + a * dt)
        if speed_limit is not None and self.speed > speed_limit:
            self.speed = max(speed_limit, self.speed - 3 * p.brake * dt)
        f = mx.forward(new_yaw)
        new_pos = self.pos + f * self.speed * dt
        # ---- collide & slide horizontal (las esferas no chocan con suelo: eso es de las patas)
        new_pos, new_yaw, pushed = self._resolve(new_pos, new_yaw)
        self.last_push = pushed
        moved = (new_pos - self.pos) / dt
        moved[1] = 0.0
        self.speed = max(0.0, float(np.dot(moved, f)))
        self.vel = f * self.speed
        if abs(mx.wrap(new_yaw - (self.yaw + self.yaw_rate * dt))) > 1e-6:
            self.yaw_rate = 0.0       # giro bloqueado (p.ej. cabeza contra la pared)
        self.pos[0], self.pos[2] = new_pos[0], new_pos[2]
        self.yaw = new_yaw
        # ---- suelo bajo cadera y pecho
        half = self.d.body_half
        hp = self.ground_probe(self.pos[0] - f[0] * half, self.pos[2] - f[2] * half, self.ground_p)
        ht = self.ground_probe(self.pos[0] + f[0] * half, self.pos[2] + f[2] * half, self.ground_t)
        hc = self.ground_probe(self.pos[0], self.pos[2], 0.5 * (self.ground_p + self.ground_t))
        if hp is None and ht is None and hc is None:
            # sin apoyo: caída (no debería ocurrir con el instinto de borde)
            self.grounded = False
            self.vel = f * self.speed
            self.events.append("fall")
            return
        ys = [h.pos[1] for h in (hp, ht, hc) if h is not None]
        gp = hp.pos[1] if hp is not None else max(ys)
        gt = ht.pos[1] if ht is not None else max(ys)
        self.ground_p, self.ground_t = gp, gt
        target_y = 0.5 * (gp + gt)
        self.pos[1], self._y_v = mx.smooth_damp(self.pos[1], target_y, self._y_v, self.p.ground_snap_smooth, self.p.dt)

    def _resolve(self, pos, yaw, iters=4):
        pushed = 0.0
        for _ in range(iters):
            C, R = self.sphere_centers(pos, yaw)
            d, n = self.w.sdf_grad(C)
            pen = R - d
            mask = pen > 1e-5
            if not mask.any():
                break
            push = np.zeros(3)
            for k in np.nonzero(mask)[0]:
                nxz = np.array([n[k, 0], 0.0, n[k, 2]])
                l = np.linalg.norm(nxz)
                if l < 0.3:        # techo/suelo: lo maneja el agachado, no el empuje lateral
                    continue
                cand = nxz / l * (pen[k] + 1e-4)
                # tomar el mayor empuje por eje
                for ax in (0, 2):
                    if abs(cand[ax]) > abs(push[ax]):
                        push[ax] = cand[ax]
            if not push.any():
                break
            pos = pos + push
            pushed += float(np.linalg.norm(push))
        return pos, yaw, pushed

    # ----------------------------------------------------------------- aire
    def start_jump(self, plan):
        self.jump = plan
        self.grounded = False
        self.vel = plan.v0.copy()
        self.speed = 0.0
        self.yaw_rate = 0.0
        self.events.append("takeoff")

    def _update_air(self, dt):
        self.vel[1] -= G * dt
        new = self.pos + self.vel * dt
        # colisiones laterales (paredes) en el aire
        from lab.core.motion import body_pitch
        pc = body_pitch(self.vel[1], math.hypot(self.vel[0], self.vel[2]))
        cp, sp = math.cos(pc), math.sin(pc)
        f = mx.forward(self.yaw)
        C = np.array([new + f * (z * cp) + np.array([0.0, h * 0.85 + z * sp, 0.0]) for z, h, r in self.d.spheres])
        R = np.array([r * 0.85 for z, h, r in self.d.spheres])
        d, n = self.w.sdf_grad(C)
        for k in range(len(R)):
            if d[k] < R[k]:
                nn = n[k]
                if nn[1] > 0.7 and self.vel[1] < 0:
                    continue          # contacto desde arriba: lo resuelve el aterrizaje
                new += nn * (R[k] - d[k])
                vn = float(np.dot(self.vel, nn))
                if vn < 0:
                    self.vel -= nn * vn   # en una esquina la normal apunta arriba-atrás: "rueda" sobre el borde
        self.pos = new
        if self.vel[1] <= 0:
            f = mx.forward(self.yaw)
            half = self.d.body_half
            hs = [self.w.ground(self.pos[0] + f[0] * o, self.pos[2] + f[2] * o, self.pos[1] + 0.3, 0.3 + 0.02)
                  for o in (0.0, half)]
            hs = [h for h in hs if h is not None and h.normal[1] > 0.35]
            if hs and self.pos[1] <= max(h.pos[1] for h in hs) + 0.002:
                gy = max(h.pos[1] for h in hs)
                impact = -self.vel[1]
                self.pos[1] = gy
                self.ground_p = self.ground_t = gy
                self.grounded = True
                self.jump = None
                horiz = np.array([self.vel[0], 0.0, self.vel[2]])
                self.speed = max(0.0, float(np.dot(horiz, f))) * 0.35
                self.vel = f * self.speed
                self.yaw_rate = 0.0
                self._y_v = 0.0
                self.events.append(("land", impact))
